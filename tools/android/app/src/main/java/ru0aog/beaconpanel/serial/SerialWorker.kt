package ru0aog.beaconpanel.serial

import android.annotation.SuppressLint
import android.app.PendingIntent
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothSocket
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.hardware.usb.UsbConstants
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbManager
import android.os.Build
import android.util.Base64
import android.util.Log
import androidx.core.content.ContextCompat
import com.hoho.android.usbserial.driver.CdcAcmSerialDriver
import com.hoho.android.usbserial.driver.ProbeTable
import com.hoho.android.usbserial.driver.UsbSerialDriver
import com.hoho.android.usbserial.driver.UsbSerialPort
import com.hoho.android.usbserial.driver.UsbSerialProber
import com.hoho.android.usbserial.util.SerialInputOutputManager
import kotlinx.coroutines.*
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import ru0aog.beaconpanel.proto.Protocol
import java.io.ByteArrayOutputStream
import java.io.InputStream
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.UUID
import java.util.concurrent.Executors

class SerialWorker(private val context: Context) {

    enum class Link { DISCONNECTED, CONNECTING, CONNECTED }
    enum class Transport { NONE, USB, BLUETOOTH }

    val link = MutableStateFlow(Link.DISCONNECTED)
    val transport = MutableStateFlow(Transport.NONE)
    val portName = MutableStateFlow("")
    val lines = MutableSharedFlow<String>(extraBufferCapacity = 512)
    val pongs = MutableSharedFlow<Unit>(extraBufferCapacity = 8)

    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
    private var port: UsbSerialPort? = null
    private var ioManager: SerialInputOutputManager? = null

    private var btSocket: BluetoothSocket? = null
    private var btReadJob: Job? = null
    @Volatile private var targetBtMac: String? = null

    private var heartbeatJob: Job? = null
    private var reconnectJob: Job? = null
    @Volatile private var running = false
    @Volatile private var wantStop = false
    @Volatile private var rawTransferActive = false
    @Volatile private var aprsHold = false

    private val rawLineQueue = kotlinx.coroutines.channels.Channel<String>(
        kotlinx.coroutines.channels.Channel.UNLIMITED
    )

    private fun clearRawQueue() {
        while (rawLineQueue.tryReceive().isSuccess) {}
    }

    private val usbManager get() =
        context.getSystemService(Context.USB_SERVICE) as UsbManager

    private val btAdapter: BluetoothAdapter? get() =
        (context.getSystemService(Context.BLUETOOTH_SERVICE) as? BluetoothManager)?.adapter

    private fun isPortOpen(): Boolean = (port != null) || (btSocket?.isConnected == true)

    private fun writeBytes(bytes: ByteArray) {
        val p = port
        if (p != null) {
            p.write(bytes, 1000)
            return
        }
        val s = btSocket
        if (s != null && s.isConnected) {
            val out = s.outputStream
            out.write(bytes)
            out.flush()
            return
        }
        throw IllegalStateException("Порт закрыт")
    }

    @SuppressLint("MissingPermission")
    fun getPairedBtDevices(): List<Pair<String, String>> {
        val adapter = btAdapter ?: return emptyList()
        if (!adapter.isEnabled) return emptyList()
        return try {
            adapter.bondedDevices?.map { dev ->
                val name = dev.name?.takeIf { it.isNotBlank() } ?: "BT Device"
                name to dev.address
            }?.sortedBy { it.first } ?: emptyList()
        } catch (e: Exception) {
            Log.w(TAG, "getPairedBtDevices: ${e.message}")
            emptyList()
        }
    }

    fun connectBluetooth(mac: String) {
        targetBtMac = mac
        if (transport.value == Transport.BLUETOOTH && link.value == Link.CONNECTED) {
            closePort()
            link.value = Link.DISCONNECTED
        }
    }

    fun disconnectBluetooth() {
        targetBtMac = null
        if (transport.value == Transport.BLUETOOTH) {
            closePort()
            link.value = Link.DISCONNECTED
        }
    }

    fun pauseForAprs() {
        aprsHold = true
        closePort()
        link.value = Link.DISCONNECTED
    }

    fun resumeFromAprs() {
        aprsHold = false
    }

    fun sendRawBytes(bytes: ByteArray) {
        if (rawTransferActive || !isPortOpen()) return
        scope.launch(writeDispatcher) {
            if (rawTransferActive || !isPortOpen()) return@launch
            try {
                writeBytes(bytes)
                delay(15)
            } catch (e: Exception) {
                Log.w(TAG, "write raw failed: ${e.message}")
            }
        }
    }

    fun start() {
        if (running) return
        running = true
        wantStop = false
        reconnectJob = scope.launch { connectLoop() }
    }

    fun stop() {
        wantStop = true
        running = false
        reconnectJob?.cancel()
        heartbeatJob?.cancel()
        closePort()
        link.value = Link.DISCONNECTED
        transport.value = Transport.NONE
    }

    private val writeDispatcher = Executors.newSingleThreadExecutor().asCoroutineDispatcher()

    fun send(cmd: String) {
        if (rawTransferActive || !isPortOpen()) return
        scope.launch(writeDispatcher) {
            if (rawTransferActive || !isPortOpen()) return@launch
            try {
                writeBytes((cmd + "\r\n").toByteArray(Charsets.UTF_8))
                delay(15)
            } catch (e: Exception) {
                Log.w(TAG, "write failed: ${e.message}")
            }
        }
    }

    fun sendLines(cmds: List<String>) {
        if (rawTransferActive || !isPortOpen()) return
        scope.launch(writeDispatcher) {
            if (rawTransferActive || !isPortOpen()) return@launch
            try {
                for (c in cmds) {
                    if (rawTransferActive || !isPortOpen()) return@launch
                    writeBytes((c + "\r\n").toByteArray(Charsets.UTF_8))
                    delay(15)
                }
            } catch (e: Exception) {
                Log.w(TAG, "sendLines failed: ${e.message}")
            }
        }
    }

    /** Прямая загрузка BMP во Flash маяка по USB CDC или Bluetooth SPP (по 4096 Б на сектор с ACK) */
    suspend fun uploadPicSectors(
        slot: Int,
        bmpBytes: ByteArray,
        onProgress: (Int) -> Unit
    ): Result<Int> = withContext(writeDispatcher) {
        if (!isPortOpen()) return@withContext Result.failure(IllegalStateException("Маяк не подключён"))
        if (rawTransferActive) return@withContext Result.failure(IllegalStateException("Передача уже идёт"))

        rawTransferActive = true
        val isBt = (transport.value == Transport.BLUETOOTH)
        val padLen = (-bmpBytes.size) and 4095
        val padded = if (padLen > 0) bmpBytes + ByteArray(padLen) else bmpBytes
        val totalSecs = padded.size / 4096

        delay(80)
        clearRawQueue()
        try {
            writeBytes("STMON 0\r\n".toByteArray(Charsets.UTF_8))
            delay(100)
            clearRawQueue()

            var lastErr = ""
            for (sec in 0 until totalSecs) {
                var secOk = false
                for (attempt in 1..4) {
                    if (attempt > 1) {
                        delay(200)
                        clearRawQueue()
                    }
                    var seenLine = ""
                    writeBytes("GPIC W $slot $sec\r\n".toByteArray(Charsets.UTF_8))
                    val ready = waitRawLine(3000L) {
                        seenLine = it
                        it.contains("READY_SEC") || it.startsWith("ERR")
                    }
                    if (ready == null || !ready.contains("READY_SEC")) {
                        lastErr = if (seenLine.isNotEmpty()) "ответ: '$seenLine'" else "таймаут (порт молчит)"
                        continue
                    }

                    val secOffset = sec * 4096
                    var off = 0
                    while (off < 4096) {
                        val chunkLen = minOf(64, 4096 - off)
                        val b64Line = Base64.encodeToString(padded, secOffset + off, chunkLen, Base64.NO_WRAP) + "\r\n"
                        writeBytes(b64Line.toByteArray(Charsets.UTF_8))
                        off += chunkLen
                        delay(if (isBt) 8 else 3)
                    }
                    writeBytes("<<PIC_W_END>>\r\n".toByteArray(Charsets.UTF_8))

                    val ack = waitRawLine(3500L) { it.contains("OK_SEC $sec") || it.contains("ERR_SEC") }
                    if (ack != null && ack.contains("OK_SEC $sec")) {
                        secOk = true
                        break
                    }
                    lastErr = ack ?: "нет OK_SEC"
                }
                if (!secOk) {
                    return@withContext Result.failure(IllegalStateException("Сектор $sec/$totalSecs: $lastErr"))
                }
                onProgress(((sec + 1) * 100) / totalSecs)
            }
            Result.success(bmpBytes.size)
        } catch (e: Exception) {
            Result.failure(e)
        } finally {
            rawTransferActive = false
            try { writeBytes("STMON 1\r\n".toByteArray(Charsets.UTF_8)) } catch (_: Exception) {}
        }
    }

    /** Прямое чтение BMP из Flash маяка по USB CDC или Bluetooth SPP для предпросмотра */
    suspend fun downloadPicFromBeacon(
        slot: Int,
        onProgress: (Int) -> Unit
    ): Result<ByteArray> = withContext(writeDispatcher) {
        if (!isPortOpen()) return@withContext Result.failure(IllegalStateException("Маяк не подключён"))
        if (rawTransferActive) return@withContext Result.failure(IllegalStateException("Передача уже идёт"))

        rawTransferActive = true
        delay(80)
        clearRawQueue()
        try {
            writeBytes("STMON 0\r\n".toByteArray(Charsets.UTF_8))
            delay(100)
            clearRawQueue()

            val out = ByteArrayOutputStream()
            var targetFileSize = 245814 // дефолт 320x256 BMP
            var sec = 0
            while (out.size() < targetFileSize && sec < 234) {
                var seenLine = ""
                writeBytes("GPIC R $slot $sec\r\n".toByteArray(Charsets.UTF_8))
                val hdr = waitRawLine(3000L) {
                    seenLine = it
                    it.contains("<<PIC_SEC $sec>>") || it.startsWith("ERR")
                }
                if (hdr == null || !hdr.contains("<<PIC_SEC $sec>>")) {
                    val info = if (seenLine.isNotEmpty()) "ответ: '$seenLine'" else "таймаут"
                    return@withContext Result.failure(IllegalStateException("Сектор $sec: $info"))
                }

                val secBuf = ByteArrayOutputStream(4096)
                while (true) {
                    val ln = waitRawLine(3000L) { true }
                        ?: return@withContext Result.failure(IllegalStateException("Таймаут чтения сектора $sec"))
                    if (ln.contains("<<PIC_SEC_END>>")) break
                    val clean = ln.trim()
                    if (clean.isNotEmpty() && !clean.startsWith("[")) {
                        secBuf.write(Base64.decode(clean, Base64.DEFAULT))
                    }
                }
                val secBytes = secBuf.toByteArray()
                out.write(secBytes)

                if (sec == 0 && secBytes.size >= 54 &&
                    secBytes[0] == 'B'.code.toByte() && secBytes[1] == 'M'.code.toByte()
                ) {
                    val fsz = ByteBuffer.wrap(secBytes, 2, 4).order(ByteOrder.LITTLE_ENDIAN).int
                    if (fsz in 1024..958464) targetFileSize = fsz
                }
                sec++
                val totalSecs = (targetFileSize + 4095) / 4096
                onProgress(minOf(100, (sec * 100) / totalSecs.coerceAtLeast(1)))
            }
            val full = out.toByteArray()
            val trimmed = if (full.size > targetFileSize) full.copyOf(targetFileSize) else full
            Result.success(trimmed)
        } catch (e: Exception) {
            Result.failure(e)
        } finally {
            rawTransferActive = false
            try { writeBytes("STMON 1\r\n".toByteArray(Charsets.UTF_8)) } catch (_: Exception) {}
        }
    }

    private suspend fun waitRawLine(timeoutMs: Long, predicate: (String) -> Boolean): String? {
        return withTimeoutOrNull(timeoutMs) {
            while (true) {
                val ln = rawLineQueue.receive()
                val isEcho = !ln.startsWith("<<") && ln.contains(">>")
                if (isEcho || ln.startsWith("PONG") || ln.startsWith("STMON=")) continue
                if (predicate(ln)) return@withTimeoutOrNull ln
            }
            null
        }
    }

    private suspend fun connectLoop() {
        while (running && !wantStop) {
            if (link.value == Link.CONNECTED || aprsHold) {
                delay(250)
                continue
            }
            link.value = Link.CONNECTING

            // 1. Приоритет у USB OTG
            val dev = findDevice()
            if (dev != null && ensurePermission(dev) && openUsbPort(dev)) {
                transport.value = Transport.USB
                link.value = Link.CONNECTED
                portName.value = dev.productName ?: dev.deviceName
                send(Protocol.CMD_STMON_ON)
                startHeartbeat()
                waitDisconnect()
                continue
            }

            // 2. Если USB нет — пробуем Bluetooth SPP (если выбран модуль JDY-33)
            val mac = targetBtMac
            if (!mac.isNullOrBlank() && openBtPort(mac)) {
                transport.value = Transport.BLUETOOTH
                link.value = Link.CONNECTED
                send(Protocol.CMD_STMON_ON)
                startHeartbeat()
                waitDisconnect()
                continue
            }

            transport.value = Transport.NONE
            delay(Protocol.RECONNECT_MS)
        }
    }

    private fun buildCustomProber(): UsbSerialProber {
        val table = ProbeTable()
        for (pid in intArrayOf(0x000A, 0x000B, 0x000C, 0x000F, 0x80F4, 0xC0AF, 0x0003, 0x0005)) {
            table.addProduct(0x2E8A, pid, CdcAcmSerialDriver::class.java)
        }
        return UsbSerialProber(table)
    }

    private fun probeDriver(dev: UsbDevice): UsbSerialDriver? {
        UsbSerialProber.getDefaultProber().probeDevice(dev)?.let { return it }
        buildCustomProber().probeDevice(dev)?.let { return it }
        for (i in 0 until dev.interfaceCount) {
            if (dev.getInterface(i).interfaceClass == UsbConstants.USB_CLASS_COMM) {
                return CdcAcmSerialDriver(dev)
            }
        }
        if (dev.vendorId == 0x2E8A) {
            return CdcAcmSerialDriver(dev)
        }
        return null
    }

    private fun findDevice(): UsbDevice? {
        val devices = usbManager.deviceList.values
        devices.firstOrNull { it.vendorId == 0x2E8A && probeDriver(it) != null }?.let { return it }
        return devices.firstOrNull { probeDriver(it) != null }
    }

    private suspend fun ensurePermission(dev: UsbDevice): Boolean {
        if (usbManager.hasPermission(dev)) return true
        return suspendCancellableCoroutine { cont ->
            val flags = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
                PendingIntent.FLAG_MUTABLE or PendingIntent.FLAG_UPDATE_CURRENT
            } else {
                PendingIntent.FLAG_UPDATE_CURRENT
            }
            val intent = Intent(ACTION_USB_PERMISSION).setPackage(context.packageName)
            val pi = PendingIntent.getBroadcast(context, 0, intent, flags)
            val receiver = object : BroadcastReceiver() {
                override fun onReceive(c: Context, i: Intent) {
                    try { context.unregisterReceiver(this) } catch (_: Exception) {}
                    val granted = i.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false) ||
                        usbManager.hasPermission(dev)
                    if (cont.isActive) {
                        cont.resumeWith(Result.success(granted))
                    }
                }
            }
            ContextCompat.registerReceiver(
                context, receiver,
                IntentFilter(ACTION_USB_PERMISSION),
                ContextCompat.RECEIVER_NOT_EXPORTED
            )
            cont.invokeOnCancellation {
                try { context.unregisterReceiver(receiver) } catch (_: Exception) {}
            }
            usbManager.requestPermission(dev, pi)
        }
    }

    private fun openUsbPort(dev: UsbDevice): Boolean {
        return try {
            val driver = probeDriver(dev) ?: return false
            val conn = usbManager.openDevice(dev) ?: return false
            val p = driver.ports.firstOrNull() ?: return false
            p.open(conn)
            p.setParameters(Protocol.BAUD, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE)
            p.dtr = true
            p.rts = true
            port = p
            startUsbIo(p)
            true
        } catch (e: Exception) {
            Log.w(TAG, "openUsbPort: ${e.message}")
            closePort()
            false
        }
    }

    @SuppressLint("MissingPermission")
    private fun openBtPort(mac: String): Boolean {
        return try {
            val adapter = btAdapter ?: return false
            if (!adapter.isEnabled) return false
            val dev = adapter.getRemoteDevice(mac)
            try { adapter.cancelDiscovery() } catch (_: Exception) {}
            val sock = dev.createRfcommSocketToServiceRecord(SPP_UUID)
            sock.connect()
            btSocket = sock
            portName.value = dev.name?.takeIf { it.isNotBlank() } ?: mac
            startBtIo(sock.inputStream)
            true
        } catch (e: Exception) {
            Log.w(TAG, "openBtPort: ${e.message}")
            closePort()
            false
        }
    }

    private val rxBuf = ByteArrayOutputStream()

    private fun onBytesReceived(data: ByteArray, len: Int) {
        synchronized(rxBuf) {
            rxBuf.write(data, 0, len)
            val bytes = rxBuf.toByteArray()
            var start = 0
            for (i in bytes.indices) {
                if (bytes[i] == '\n'.code.toByte()) {
                    val line = String(bytes, start, i - start, Charsets.UTF_8).trimEnd('\r')
                    dispatch(line)
                    start = i + 1
                }
            }
            rxBuf.reset()
            if (start < bytes.size) {
                rxBuf.write(bytes, start, bytes.size - start)
            }
        }
    }

    private fun startUsbIo(p: UsbSerialPort) {
        val listener = object : SerialInputOutputManager.Listener {
            override fun onNewData(data: ByteArray) {
                onBytesReceived(data, data.size)
            }

            override fun onRunError(e: Exception) {
                if (rawTransferActive) {
                    Log.w(TAG, "io warning during flash write: ${e.message}")
                    return
                }
                Log.w(TAG, "usb io error: ${e.message}")
                link.value = Link.DISCONNECTED
            }
        }
        ioManager = SerialInputOutputManager(p, listener).also {
            Executors.newSingleThreadExecutor().submit(it)
        }
    }

    private fun startBtIo(input: InputStream) {
        btReadJob?.cancel()
        btReadJob = scope.launch(Dispatchers.IO) {
            val buf = ByteArray(512)
            try {
                while (isActive && btSocket?.isConnected == true) {
                    val n = input.read(buf)
                    if (n < 0) break
                    if (n > 0) onBytesReceived(buf, n)
                }
            } catch (e: Exception) {
                Log.w(TAG, "bt io error: ${e.message}")
            } finally {
                if (transport.value == Transport.BLUETOOTH) {
                    link.value = Link.DISCONNECTED
                }
            }
        }
    }

    private fun dispatch(line: String) {
        if (line.isEmpty()) return
        if (rawTransferActive) {
            rawLineQueue.trySend(line)
            return
        }

        val normalized = line.trim().uppercase()
        if (normalized == "PONG") {
            pongs.tryEmit(Unit)
            return
        }
        if (normalized.substringAfterLast(">>", "").trim() == "PING" || normalized == "PING") {
            return
        }
        lines.tryEmit(line)
    }

    private fun startHeartbeat() {
        heartbeatJob?.cancel()
        heartbeatJob = scope.launch {
            while (isActive && link.value == Link.CONNECTED) {
                if (!rawTransferActive) send(Protocol.CMD_PING)
                delay(Protocol.HEARTBEAT_MS)
            }
        }
    }

    private suspend fun waitDisconnect() {
        while (running && link.value == Link.CONNECTED) delay(200)
        heartbeatJob?.cancel()
        closePort()
    }

    private fun closePort() {
        ioManager?.stop()
        ioManager = null
        btReadJob?.cancel()
        btReadJob = null
        try { port?.close() } catch (_: Exception) {}
        port = null
        try { btSocket?.close() } catch (_: Exception) {}
        btSocket = null
        synchronized(rxBuf) { rxBuf.reset() }
        transport.value = Transport.NONE
    }

    companion object {
        private const val TAG = "SerialWorker"
        private const val ACTION_USB_PERMISSION = "ru0aog.beaconpanel.USB_PERMISSION"
        private val SPP_UUID: UUID = UUID.fromString("00001101-0000-1000-8000-00805F9B34FB")
    }
}

