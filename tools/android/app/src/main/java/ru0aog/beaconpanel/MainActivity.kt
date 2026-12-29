package ru0aog.beaconpanel

import android.Manifest
import android.annotation.SuppressLint
import android.content.Context
import android.content.pm.PackageManager
import android.location.Location
import android.location.LocationManager
import android.os.Build
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.compose.setContent
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.material3.MaterialTheme
import androidx.compose.runtime.*
import androidx.core.content.ContextCompat
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch
import ru0aog.beaconpanel.proto.Protocol
import ru0aog.beaconpanel.proto.Protocol.STATE_NAMES
import ru0aog.beaconpanel.serial.SerialWorker
import ru0aog.beaconpanel.ui.PanelScreen
import ru0aog.beaconpanel.ui.PanelState
import java.util.Locale

class MainActivity : ComponentActivity() {

    private lateinit var worker: SerialWorker

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        worker = SerialWorker(this)
        worker.start()

        val prefs = getSharedPreferences("beacon_panel", Context.MODE_PRIVATE)
        val savedBtMac = prefs.getString("bt_mac", null)
        if (!savedBtMac.isNullOrBlank()) {
            worker.connectBluetooth(savedBtMac)
        }

        setContent {
            MaterialTheme {
                var ui by remember {
                    mutableStateOf(
                        PanelState(
                            airFreq = prefs.getString("air_freq", "14075000") ?: "14075000",
                            airMode = prefs.getString("air_mode", "CW") ?: "CW",
                            airParam = prefs.getString("air_param", "20") ?: "20",
                            airSubLabel = prefs.getString("air_sub_label", null),
                            airRttyShift = prefs.getString("air_rtty_shift", "170") ?: "170",
                            airRttyInv = prefs.getBoolean("air_rtty_inv", false),
                            airSstvSlot = prefs.getInt("air_sstv_slot", 0),
                            airUseRsid = prefs.getBoolean("air_use_rsid", false),
                            airText = prefs.getString("air_text", "VVV DE {CALL}/B {LOC}") ?: "VVV DE {CALL}/B {LOC}"
                        )
                    )
                }
                var btDevices by remember { mutableStateOf<List<Pair<String, String>>>(emptyList()) }
                val scope = rememberCoroutineScope()

                // Буферы приёма многострочных ответов с маяка
                var readingTx by remember { mutableStateOf(false) }
                val txBuf = remember { mutableStateListOf<String>() }

                var readingSet by remember { mutableStateOf(false) }
                val setBuf = remember { mutableStateListOf<String>() }
                var pendingKeyFreq by remember { mutableStateOf<String?>(null) }

                var readingSched by remember { mutableStateOf(false) }
                val schedBuf = remember { mutableStateListOf<String>() }

                var readingStats by remember { mutableStateOf(false) }
                val statsBuf = remember { mutableStateListOf<String>() }

                LaunchedEffect(Unit) {
                    worker.lines.collect { line ->
                        val trimmed = line.trim()
                        if (trimmed == "PONG") return@collect
                        if (Regex(">>\\s*PING\\s*$").containsMatchIn(line)) return@collect

                        // 1. Поток чтения TX.TXT (GTXREAD)
                        if ("<<TX_BEGIN>>" in trimmed) {
                            readingTx = true
                            txBuf.clear()
                            return@collect
                        }
                        if ("<<TX_END>>" in trimmed && readingTx) {
                            readingTx = false
                            val parsed = Protocol.parseTxTxt(txBuf.toList())
                            ui = ui.copy(txData = parsed, bannerMsg = "TX.TXT загружен (${parsed.tasks.size} задач)")
                            return@collect
                        }
                        if (readingTx) {
                            txBuf.add(line)
                            return@collect
                        }

                        // 2. Поток чтения SET.TXT (GSETREAD)
                        if ("<<SET_BEGIN>>" in trimmed) {
                            readingSet = true
                            setBuf.clear()
                            return@collect
                        }
                        if ("<<SET_END>>" in trimmed && readingSet) {
                            readingSet = false
                            val parsed = Protocol.parseSetTxt(setBuf.toList())
                            val kf = pendingKeyFreq
                            if (kf != null) {
                                pendingKeyFreq = null
                                val updVals = parsed.values.toMutableMap()
                                updVals["KEY_FREQ"] = kf
                                val updatedSet = parsed.copy(values = updVals)
                                ui = ui.copy(setData = updatedSet, bannerMsg = "[KEY_FREQ]=$kf Гц записан")
                                worker.sendLines(Protocol.buildSetWriteCommands(updatedSet))
                            } else {
                                ui = ui.copy(setData = parsed, bannerMsg = "SET.TXT загружен")
                            }
                            return@collect
                        }
                        if (readingSet) {
                            setBuf.add(line)
                            return@collect
                        }

                        // 3. Таблица SCHED
                        if (trimmed.startsWith("+-----+------+")) {
                            if (!readingSched) {
                                readingSched = true
                                schedBuf.clear()
                            }
                            schedBuf.add(line)
                            return@collect
                        }
                        if (readingSched) {
                            schedBuf.add(line)
                            if (trimmed.startsWith("след. старт")) {
                                readingSched = false
                                ui = ui.copy(schedLines = schedBuf.toList())
                            }
                            return@collect
                        }

                        // 4. Экран состояния STATS
                        if (trimmed.startsWith("===")) {
                            if (!readingStats) {
                                readingStats = true
                                statsBuf.clear()
                                statsBuf.add(line)
                                return@collect
                            } else {
                                statsBuf.add(line)
                                readingStats = false
                                ui = ui.copy(statsLines = statsBuf.toList())
                                return@collect
                            }
                        }
                        if (readingStats) {
                            statsBuf.add(line)
                            return@collect
                        }

                        // 5. Обычная телеметрия [ST] и одиночные ответы
                        val prevState = ui.rawState
                        val prevPending = ui.pendingCmd
                        val prevLoopCmd = ui.loopCmd
                        val wasTx = ui.lampOn

                        val nextUi = handleLine(ui, line)
                        ui = nextUi

                        // После окончания RSID запускаем основную моду через 1000 мс
                        if (prevPending != null && nextUi.rawState == 2 && nextUi.rsidSeenTx) {
                            val cmd = prevPending
                            ui = ui.copy(pendingCmd = null, rsidSeenTx = false)
                            scope.launch {
                                delay(1000L)
                                if (ui.connected) worker.send(cmd)
                            }
                        } else if (ui.txLoopOn && prevLoopCmd != null && nextUi.rawState == 2 && (wasTx || prevState in listOf(6, 7, 8))) {
                            val cmd = prevLoopCmd
                            scope.launch {
                                delay(1000L)
                                if (ui.connected && ui.txLoopOn) worker.send(cmd)
                            }
                        }
                    }
                }

                fun sendPhoneLocationToBeacon() {
                    if (!ui.connected) {
                        ui = ui.copy(bannerMsg = "Маяк не подключён")
                        return
                    }
                    val loc = readBestPhoneLocation(this@MainActivity)
                    if (loc == null) {
                        ui = ui.copy(bannerMsg = "GPS телефона: нет координат (включите геолокацию)")
                        return
                    }
                    val latStr = String.format(Locale.US, "%.6f", loc.latitude)
                    val lonStr = String.format(Locale.US, "%.6f", loc.longitude)
                    worker.send("SETGPS $latStr $lonStr")
                    ui = ui.copy(bannerMsg = "GPS телефона отправлен: $latStr, $lonStr")
                }

                val locPermLauncher = rememberLauncherForActivityResult(
                    contract = ActivityResultContracts.RequestMultiplePermissions()
                ) { grants ->
                    val granted = grants[Manifest.permission.ACCESS_FINE_LOCATION] == true ||
                        grants[Manifest.permission.ACCESS_COARSE_LOCATION] == true
                    if (granted) {
                        sendPhoneLocationToBeacon()
                    } else {
                        ui = ui.copy(bannerMsg = "Нет разрешения на геолокацию телефона")
                    }
                }

                val latestUi by rememberUpdatedState(ui)
                LaunchedEffect(ui.connected) {
                    delay(1000L)
                    while (ui.connected) {
                        val cur = latestUi
                        val isBusyTx = cur.lampOn || cur.rawState in listOf(6, 7, 8)
                        if (cur.connected && !isBusyTx) {
                            worker.send("TIME")
                            worker.send("GGPS")
                        }
                        delay(1000L)
                    }
                }

                fun refreshBtList() {
                    btDevices = worker.getPairedBtDevices()
                }

                val btPermLauncher = rememberLauncherForActivityResult(
                    contract = ActivityResultContracts.RequestMultiplePermissions()
                ) { grants ->
                    val ok = grants[Manifest.permission.BLUETOOTH_CONNECT] == true
                    if (ok) {
                        refreshBtList()
                    } else {
                        ui = ui.copy(bannerMsg = "Нет разрешения Bluetooth для поиска JDY-33")
                    }
                }

                LaunchedEffect(Unit) {
                    if (Build.VERSION.SDK_INT < Build.VERSION_CODES.S ||
                        ContextCompat.checkSelfPermission(this@MainActivity, Manifest.permission.BLUETOOTH_CONNECT) == PackageManager.PERMISSION_GRANTED
                    ) {
                        refreshBtList()
                    }
                }

                LaunchedEffect(Unit) {
                    worker.link.collect { l ->
                        if (l == SerialWorker.Link.CONNECTED) {
                            val via = if (worker.transport.value == SerialWorker.Transport.BLUETOOTH) {
                                "BT (${worker.portName.value})"
                            } else {
                                "USB OTG"
                            }
                            ui = ui.copy(
                                connected = true,
                                linkLabel = via,
                                statusText = "CONNECTED",
                                bannerMsg = "Маяк подключён: $via"
                            )
                            worker.send("GREV")
                            worker.send("GFREQ")
                            worker.send("SYSMODE")
                            worker.send("TIME")
                            worker.send("GGPS")
                            delay(250)
                            worker.send("GTXREAD")
                            delay(250)
                            worker.send("GSETREAD")
                        } else {
                            readingTx = false
                            readingSet = false
                            readingSched = false
                            readingStats = false
                            ui = ui.copy(
                                connected = false, linkLabel = "ОТКЛ", lampOn = false, rawState = null,
                                statusText = "DISCONNECTED", stInfo = "—",
                                rtcTime = "—", gpsInfo = "—",
                                progMax = 0, progValue = 0, txEcho = "",
                                pendingCmd = null, rsidSeenTx = false, txLoopOn = false,
                                bannerMsg = "Ожидание подключения USB OTG или Bluetooth..."
                            )
                        }
                    }
                }

                PanelScreen(
                    state = ui,
                    btDevices = btDevices,
                    onRefreshBt = {
                        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S &&
                            ContextCompat.checkSelfPermission(this@MainActivity, Manifest.permission.BLUETOOTH_CONNECT) != PackageManager.PERMISSION_GRANTED
                        ) {
                            btPermLauncher.launch(
                                arrayOf(
                                    Manifest.permission.BLUETOOTH_CONNECT,
                                    Manifest.permission.BLUETOOTH_SCAN
                                )
                            )
                        } else {
                            refreshBtList()
                        }
                    },
                    onConnectBt = { mac, name ->
                        prefs.edit().putString("bt_mac", mac).apply()
                        worker.connectBluetooth(mac)
                        ui = ui.copy(bannerMsg = "Подключение по Bluetooth к $name...")
                    },
                    onDisconnectBt = {
                        prefs.edit().remove("bt_mac").apply()
                        worker.disconnectBluetooth()
                        ui = ui.copy(bannerMsg = "Bluetooth отключён")
                    },
                    onSend = { cmd -> worker.send(cmd) },
                    onSendPhoneGps = {
                        val hasFine = ContextCompat.checkSelfPermission(
                            this@MainActivity, Manifest.permission.ACCESS_FINE_LOCATION
                        ) == PackageManager.PERMISSION_GRANTED
                        val hasCoarse = ContextCompat.checkSelfPermission(
                            this@MainActivity, Manifest.permission.ACCESS_COARSE_LOCATION
                        ) == PackageManager.PERMISSION_GRANTED
                        if (hasFine || hasCoarse) {
                            sendPhoneLocationToBeacon()
                        } else {
                            locPermLauncher.launch(
                                arrayOf(
                                    Manifest.permission.ACCESS_FINE_LOCATION,
                                    Manifest.permission.ACCESS_COARSE_LOCATION
                                )
                            )
                        }
                    },
                    onUploadPic = { slot, bytes, onProg ->
                        worker.uploadPicSectors(slot, bytes, onProg)
                    },
                    onDownloadPic = { slot, onProg ->
                        worker.downloadPicFromBeacon(slot, onProg)
                    },
                    onStartTx = { rsidCmd, mainCmd, isLoop ->
                        ui = ui.copy(
                            txLoopOn = isLoop,
                            loopCmd = if (isLoop) mainCmd else null,
                            pendingCmd = if (rsidCmd != null) mainCmd else null,
                            rsidSeenTx = false
                        )
                        if (rsidCmd != null) {
                            worker.send(rsidCmd)
                        } else {
                            worker.send(mainCmd)
                        }
                    },
                    onStopTx = {
                        ui = ui.copy(
                            pendingCmd = null,
                            rsidSeenTx = false,
                            txLoopOn = false,
                            loopCmd = null
                        )
                        worker.send(Protocol.CMD_TXSTOP)
                    },
                    onToggleRev = {
                        worker.send(if (ui.revOn) "GREV 0" else "GREV 1")
                    },
                    onSetSysMode = { targetMode ->
                        if (targetMode == "APRS") {
                            if (!ui.connected) {
                                ui = ui.copy(bannerMsg = "Сначала подключите маяк по USB или BT")
                            } else {
                                worker.send("SYSMODE APRS")
                                scope.launch {
                                    delay(300L)
                                    worker.pauseForAprs()
                                    ui = ui.copy(
                                        sysMode = "APRS",
                                        aprsPaused = true,
                                        bannerMsg = "Режим АПРС (KISS TNC): канал освобождён для APRSdroid"
                                    )
                                }
                            }
                        } else {
                            if (ui.aprsPaused) {
                                ui = ui.copy(aprsPaused = false, bannerMsg = "Выход из АПРС в $targetMode...")
                                worker.resumeFromAprs()
                                scope.launch {
                                    delay(600L)
                                    worker.sendRawBytes(byteArrayOf(0xC0.toByte(), 0xFF.toByte(), 0xC0.toByte(), 0x0D, 0x0A))
                                    delay(100L)
                                    worker.send("SYSMODE $targetMode")
                                    worker.send("STMON 1")
                                    worker.send("SYSMODE")
                                }
                            } else {
                                worker.send("SYSMODE $targetMode")
                                worker.send("STMON 1")
                                worker.send("SYSMODE")
                            }
                        }
                    },
                    onSetKeyFreq = { freqStr ->
                        val f = freqStr.toLongOrNull()
                        if (f != null && f in 8000L..256000000L && ui.connected) {
                            pendingKeyFreq = freqStr
                            worker.send("GSETREAD")
                        }
                    },
                    onAirChange = { nextState ->
                        ui = nextState
                        prefs.edit()
                            .putString("air_freq", nextState.airFreq)
                            .putString("air_mode", nextState.airMode)
                            .putString("air_param", nextState.airParam)
                            .putString("air_sub_label", nextState.airSubLabel)
                            .putString("air_rtty_shift", nextState.airRttyShift)
                            .putBoolean("air_rtty_inv", nextState.airRttyInv)
                            .putInt("air_sstv_slot", nextState.airSstvSlot)
                            .putBoolean("air_use_rsid", nextState.airUseRsid)
                            .putString("air_text", nextState.airText)
                            .apply()
                    },
                    onTxDataChange = { updated -> ui = ui.copy(txData = updated) },
                    onWriteTx = { data ->
                        worker.sendLines(Protocol.buildTxWriteCommands(data))
                        ui = ui.copy(bannerMsg = "Запись TX.TXT на маяк...")
                        scope.launch {
                            delay(1300L)
                            worker.send("SCHED")
                            delay(300L)
                            worker.send("GTXREAD")
                        }
                    },
                    onSetDataChange = { updated -> ui = ui.copy(setData = updated) },
                    onWriteSet = { data ->
                        worker.sendLines(Protocol.buildSetWriteCommands(data))
                        ui = ui.copy(bannerMsg = "Запись SET.TXT на маяк...")
                        scope.launch {
                            delay(1600L)
                            worker.send("GSETREAD")
                        }
                    }
                )
            }
        }
    }

    private fun handleLine(ui: PanelState, line: String): PanelState {
        val trimmed = line.trim()
        if (trimmed == "GREV=1" || trimmed == "GREV=0") {
            return ui.copy(revOn = trimmed.endsWith("1"))
        }
        val mFreq = Regex("^GFREQ=(\\d+)$").find(trimmed)
        if (mFreq != null) {
            val f = mFreq.groupValues[1]
            return ui.copy(beaconFreq = f, airFreq = f)
        }
        val mSys = Regex("""^(?:OK:\s*)?SYSMODE=(BEACON|CW|APRS)\b""").find(trimmed)
        if (mSys != null) {
            return ui.copy(sysMode = mSys.groupValues[1], aprsPaused = (mSys.groupValues[1] == "APRS"))
        }
        val mTime = Regex("""(\d{4}-\d{2}-\d{2}\s+\d{2}:\d{2}:\d{2})""").find(trimmed)
        if (mTime != null && !trimmed.startsWith("[")) {
            return ui.copy(rtcTime = "${mTime.groupValues[1]} UTC")
        }
        val mGps = Regex("""^GGPS=(\d+)\s+coords="([^"]*)"\s+loc=([^\s]+)""").find(trimmed)
        if (mGps != null) {
            val fix = mGps.groupValues[1] == "1"
            val coords = mGps.groupValues[2]
            val loc = mGps.groupValues[3]
            val info = if (fix && coords != "NA") "$coords [$loc]" else "нет фикса (NA)"
            return ui.copy(gpsInfo = info)
        }
        if (trimmed.startsWith("OK:") || trimmed.startsWith("OK ") || trimmed.startsWith("ERR") ||
            trimmed.startsWith("TX:") || trimmed.startsWith("GTX:") || trimmed.startsWith("GSET:")) {
            return ui.copy(bannerMsg = trimmed)
        }
        if (trimmed.startsWith("[SCAN]") || trimmed.startsWith("[INIT]")) {
            return ui.copy(
                bannerMsg = trimmed,
                statsLines = (ui.statsLines + trimmed).takeLast(40)
            )
        }

        val st = Protocol.parseSt(line) ?: return ui

        if (st.mode == "KEY") {
            return if (st.state == 7) {
                ui.copy(rawState = 7, lampOn = true, statusText = "TX_ACTIVE mode=KEY", stInfo = "KEY")
            } else {
                ui.copy(
                    rawState = st.state, lampOn = false, progValue = 0,
                    statusText = "${STATE_NAMES[st.state] ?: "ST${st.state}"} mode=KEY",
                    stInfo = STATE_NAMES[st.state] ?: "—"
                )
            }
        }

        if (st.waitStr != null) {
            return ui.copy(
                rawState = 6, lampOn = false, progValue = 0,
                statusText = "WAIT_SLOT mode=${st.mode} до старта ${st.waitStr}",
                stInfo = "${st.mode} ${st.freq ?: "-"} Гц (${st.waitStr})"
            )
        }

        val name = STATE_NAMES[st.state] ?: "ST${st.state}"
        val newTx = st.state == 2 || st.state == 6 || (st.state == 7 && !ui.lampOn)
        val echoBase = if (newTx) "" else ui.txEcho
        val appendChar = st.state == 7 && st.ch != null && (newTx || (st.symIdx != null && st.symIdx != ui.txLastSymIdx))
        val newEcho = if (appendChar) echoBase + st.ch else echoBase
        val newLastSymIdx = when {
            st.state != 7 -> null
            appendChar -> st.symIdx
            newTx -> st.symIdx
            else -> ui.txLastSymIdx
        }
        val seenRsid = ui.rsidSeenTx || (ui.pendingCmd != null && st.mode == "RSID" && st.state in listOf(6, 7, 8))

        return ui.copy(
            rawState = st.state,
            lampOn = st.state == 7,
            rsidSeenTx = seenRsid,
            statusText = "$name mode=${st.mode ?: "-"} freq=${st.freq ?: "-"}",
            stInfo = if (st.mode != null) "${st.mode} ${st.freq ?: "-"} Гц" else name,
            progMax = st.symTotal ?: ui.progMax,
            progValue = if (st.state == 7) (st.symIdx ?: ui.progValue) else 0,
            txEcho = newEcho,
            txLastSymIdx = newLastSymIdx
        )
    }

    override fun onDestroy() {
        worker.stop()
        super.onDestroy()
    }

    @SuppressLint("MissingPermission")
    private fun readBestPhoneLocation(context: Context): Location? {
        val lm = context.getSystemService(Context.LOCATION_SERVICE) as? LocationManager ?: return null
        val providers = listOf(
            LocationManager.GPS_PROVIDER,
            LocationManager.NETWORK_PROVIDER,
            LocationManager.PASSIVE_PROVIDER
        )
        var best: Location? = null
        for (prov in providers) {
            val loc = try {
                if (lm.isProviderEnabled(prov)) lm.getLastKnownLocation(prov) else null
            } catch (_: Exception) {
                null
            } ?: continue
            if (best == null || loc.time > best.time) {
                best = loc
            }
        }
        return best
    }
}

