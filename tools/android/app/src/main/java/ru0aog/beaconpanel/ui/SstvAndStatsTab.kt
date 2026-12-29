package ru0aog.beaconpanel.ui

import android.content.Context
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Canvas
import android.graphics.Color as AndroidColor
import android.graphics.Paint
import android.graphics.Rect
import android.net.Uri
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.foundation.horizontalScroll
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlinx.coroutines.launch
import java.io.ByteArrayOutputStream
import java.nio.ByteBuffer
import java.nio.ByteOrder


@Composable
fun SstvAndStatsTab(
    statsLines: List<String>,
    onRefreshStats: () -> Unit,
    onUploadPic: suspend (slot: Int, bmpBytes: ByteArray, onProgress: (Int) -> Unit) -> Result<Int>,
    onDownloadPic: suspend (slot: Int, onProgress: (Int) -> Unit) -> Result<ByteArray>
) {
    val ctx = LocalContext.current
    val scope = rememberCoroutineScope()

    val writeSlot = 0 // пользовательский слот #0 -> PIC_00.BMP
    var readSlot by remember { mutableIntStateOf(0) }
    var isHd by remember { mutableStateOf(true) }
    var fillCrop by remember { mutableStateOf(true) }
    var lastUri by remember { mutableStateOf<Uri?>(null) }
    var previewBmp by remember { mutableStateOf<Bitmap?>(null) }
    var busy by remember { mutableStateOf(false) }
    var xferPct by remember { mutableIntStateOf(0) }
    var statusMsg by remember { mutableStateOf("Выберите фото из галереи или прочитайте слот с платы") }

    val targetW = if (isHd) 640 else 320
    val targetH = if (isHd) 496 else 256

    LaunchedEffect(Unit) {
        if (previewBmp == null) {
            previewBmp = makeColorBars(targetW, targetH)
        }
    }

    fun reloadFromLastUri(w: Int, h: Int, crop: Boolean) {
        val u = lastUri ?: return
        val bmp = loadAndFitBitmap(ctx, u, w, h, crop)
        if (bmp != null) {
            previewBmp = bmp
            statusMsg = "Подготовлено: ${w}×${h} (${if (crop) "Заполнение" else "Вписать"})"
        }
    }

    val galleryLauncher = rememberLauncherForActivityResult(
        contract = ActivityResultContracts.GetContent()
    ) { uri: Uri? ->
        if (uri != null) {
            try {
                lastUri = uri
                val bmp = loadAndFitBitmap(ctx, uri, targetW, targetH, fillCrop)
                if (bmp != null) {
                    previewBmp = bmp
                    statusMsg = "Подготовлено: ${targetW}×${targetH} (${if (isHd) "Расширенный ~930 КБ" else "Стандарт ~240 КБ"})"
                } else {
                    statusMsg = "Ошибка: не удалось декодировать изображение"
                }
            } catch (e: Exception) {
                statusMsg = "Ошибка загрузки фото: ${e.message}"
            }
        }
    }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .verticalScroll(rememberScrollState())
            .padding(10.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp)
    ) {
        // --- Блок 1: Загрузка и чтение картинки SSTV по USB Serial ---
        Card(modifier = Modifier.fillMaxWidth()) {
            Column(Modifier.padding(10.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                Text("Картинка SSTV (прямая загрузка по USB)", fontWeight = FontWeight.Bold, fontSize = 15.sp)

                Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                    FilterChip(
                        selected = !isHd,
                        onClick = {
                            if (!busy) {
                                isHd = false
                                if (lastUri != null) reloadFromLastUri(320, 256, fillCrop)
                                else previewBmp?.let { previewBmp = resizeExact(it, 320, 256) }
                            }
                        },
                        label = { Text("320×256", fontSize = 12.sp) }
                    )
                    FilterChip(
                        selected = isHd,
                        onClick = {
                            if (!busy) {
                                isHd = true
                                if (lastUri != null) reloadFromLastUri(640, 496, fillCrop)
                                else previewBmp?.let { previewBmp = resizeExact(it, 640, 496) }
                            }
                        },
                        label = { Text("640×496 HD", fontSize = 12.sp) }
                    )
                    FilterChip(
                        selected = fillCrop,
                        onClick = {
                            if (!busy) {
                                fillCrop = !fillCrop
                                if (lastUri != null) reloadFromLastUri(targetW, targetH, fillCrop)
                            }
                        },
                        label = { Text(if (fillCrop) "Заполнить" else "Вписать", fontSize = 12.sp) }
                    )
                }

                previewBmp?.let { bmp ->
                    Box(
                        modifier = Modifier
                            .fillMaxWidth()
                            .height(180.dp)
                            .background(Color.Black),
                        contentAlignment = Alignment.Center
                    ) {
                        Image(
                            bitmap = bmp.asImageBitmap(),
                            contentDescription = "Предпросмотр SSTV",
                            modifier = Modifier.fillMaxHeight()
                        )
                    }
                }

                if (busy) {
                    LinearProgressIndicator(
                        progress = { xferPct / 100f },
                        modifier = Modifier.fillMaxWidth().height(6.dp)
                    )
                }

                Text(statusMsg, fontSize = 12.sp, color = Color(0xFF333333))

                Row(
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                    verticalAlignment = Alignment.CenterVertically
                ) {
                    Text("Просмотр:", fontSize = 12.sp, color = Color.DarkGray)
                    listOf(0 to "#0 Своя", 1 to "#1", 2 to "#2", 3 to "#3").forEach { (id, lbl) ->
                        FilterChip(
                            selected = (readSlot == id),
                            onClick = { if (!busy) readSlot = id },
                            label = { Text(lbl, fontSize = 12.sp) }
                        )
                    }
                }

                Row(horizontalArrangement = Arrangement.spacedBy(6.dp), modifier = Modifier.fillMaxWidth()) {
                    Button(
                        onClick = { galleryLauncher.launch("image/*") },
                        enabled = !busy,
                        modifier = Modifier.weight(1f),
                        contentPadding = PaddingValues(horizontal = 8.dp)
                    ) {
                        Text("Галерея", maxLines = 1, softWrap = false)
                    }

                    OutlinedButton(
                        onClick = {
                            scope.launch {
                                busy = true
                                xferPct = 0
                                statusMsg = "Чтение слота #$readSlot с маяка..."
                                val res = onDownloadPic(readSlot) { pct ->
                                    xferPct = pct
                                    statusMsg = "Чтение слота #$readSlot: $pct%"
                                }
                                res.onSuccess { bytes ->
                                    val decoded = BitmapFactory.decodeByteArray(bytes, 0, bytes.size)
                                    if (decoded != null) {
                                        previewBmp = decoded
                                        isHd = (decoded.width >= 640)
                                        statusMsg = "Прочитано с маяка (#$readSlot): ${decoded.width}×${decoded.height}"
                                    } else {
                                        statusMsg = "Ошибка декодирования BMP из слота #$readSlot"
                                    }
                                }.onFailure { err ->
                                    statusMsg = "Ошибка чтения: ${err.message}"
                                }
                                busy = false
                            }
                        },
                        enabled = !busy,
                        modifier = Modifier.weight(1f),
                        contentPadding = PaddingValues(horizontal = 8.dp)
                    ) {
                        Text("С платы", maxLines = 1, softWrap = false)
                    }

                    OutlinedButton(
                        onClick = {
                            val bmp = previewBmp ?: return@OutlinedButton
                            scope.launch {
                                busy = true
                                xferPct = 0
                                val bmpBytes = encodeBmp24(bmp)
                                statusMsg = "Запись в слот #$writeSlot (${bmpBytes.size / 1024} КБ)..."
                                val res = onUploadPic(writeSlot, bmpBytes) { pct ->
                                    xferPct = pct
                                    statusMsg = "Запись слота #$writeSlot во Flash: $pct%"
                                }
                                res.onSuccess { sz ->
                                    statusMsg = "Готово! Слот #$writeSlot записан (${sz / 1024} КБ)"
                                }.onFailure { err ->
                                    statusMsg = "Ошибка записи: ${err.message}"
                                }
                                busy = false
                            }
                        },
                        enabled = !busy,
                        modifier = Modifier.weight(1f),
                        contentPadding = PaddingValues(horizontal = 8.dp)
                    ) {
                        Text("Записать #0", maxLines = 1, softWrap = false)
                    }
                }
            }
        }

        // --- Блок 2: Окно состояния (STATS) ---
        Card(modifier = Modifier.fillMaxWidth()) {
            Column(Modifier.padding(10.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(8.dp)
                ) {
                    Text(
                        "Состояние (STATS)",
                        fontWeight = FontWeight.Bold,
                        fontSize = 15.sp,
                        modifier = Modifier.weight(1f)
                    )
                    OutlinedButton(
                        onClick = onRefreshStats,
                        contentPadding = PaddingValues(horizontal = 12.dp, vertical = 6.dp)
                    ) {
                        Text("Обновить", maxLines = 1, softWrap = false)
                    }
                }

                val bodyText = if (statsLines.isEmpty()) {
                    "Нажмите «Обновить» для запроса телеметрии STATS с маяка"
                } else {
                    statsLines.joinToString("\n")
                }

                Box(
                    modifier = Modifier
                        .fillMaxWidth()
                        .horizontalScroll(rememberScrollState())
                        .background(Color(0xFFF3F4F6))
                        .padding(8.dp)
                ) {
                    Text(
                        text = bodyText,
                        fontSize = 10.sp,
                        fontFamily = FontFamily.Monospace,
                        lineHeight = 13.5.sp,
                        softWrap = false
                    )
                }
            }
        }
    }
}

private fun makeColorBars(w: Int, h: Int): Bitmap {
    val bmp = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888)
    val canvas = Canvas(bmp)
    val paint = Paint()
    val colors = intArrayOf(
        AndroidColor.rgb(235, 235, 235),
        AndroidColor.rgb(235, 235, 0),
        AndroidColor.rgb(0, 235, 235),
        AndroidColor.rgb(0, 235, 0),
        AndroidColor.rgb(235, 0, 235),
        AndroidColor.rgb(235, 0, 0),
        AndroidColor.rgb(0, 0, 235),
        AndroidColor.rgb(16, 16, 16)
    )
    for (i in colors.indices) {
        paint.color = colors[i]
        val left = (i * w) / colors.size
        val right = ((i + 1) * w) / colors.size
        canvas.drawRect(left.toFloat(), 0f, right.toFloat(), h.toFloat(), paint)
    }
    return bmp
}

private fun resizeExact(src: Bitmap, w: Int, h: Int): Bitmap {
    if (src.width == w && src.height == h) return src
    return Bitmap.createScaledBitmap(src, w, h, true)
}

private fun stepDownScale(src: Bitmap, dstW: Int, dstH: Int): Bitmap {
    var cur = src
    while (cur.width / 2 >= dstW && cur.height / 2 >= dstH) {
        val nextW = (cur.width / 2).coerceAtLeast(dstW)
        val nextH = (cur.height / 2).coerceAtLeast(dstH)
        val next = Bitmap.createScaledBitmap(cur, nextW, nextH, true)
        if (cur !== src) cur.recycle()
        cur = next
    }
    if (cur.width == dstW && cur.height == dstH) return cur
    val finalBmp = Bitmap.createScaledBitmap(cur, dstW, dstH, true)
    if (cur !== src) cur.recycle()
    return finalBmp
}

private fun loadAndFitBitmap(ctx: Context, uri: Uri, tw: Int, th: Int, fillCrop: Boolean): Bitmap? {
    val raw = ctx.contentResolver.openInputStream(uri)?.use { BitmapFactory.decodeStream(it) } ?: return null
    val out = Bitmap.createBitmap(tw, th, Bitmap.Config.ARGB_8888)
    val canvas = Canvas(out)
    canvas.drawColor(AndroidColor.BLACK)

    val scale = if (fillCrop) {
        maxOf(tw.toFloat() / raw.width, th.toFloat() / raw.height)
    } else {
        minOf(tw.toFloat() / raw.width, th.toFloat() / raw.height)
    }
    val dw = (raw.width * scale).toInt().coerceAtLeast(1)
    val dh = (raw.height * scale).toInt().coerceAtLeast(1)
    val dx = (tw - dw) / 2
    val dy = (th - dh) / 2

    val scaled = stepDownScale(raw, dw, dh)
    val paint = Paint(Paint.FILTER_BITMAP_FLAG or Paint.DITHER_FLAG)
    canvas.drawBitmap(scaled, null, Rect(dx, dy, dx + dw, dy + dh), paint)

    if (scaled !== raw) scaled.recycle()
    raw.recycle()
    return out
}

private fun encodeBmp24(bmp: Bitmap): ByteArray {
    val w = bmp.width
    val h = bmp.height
    val stride = ((w * 3) + 3) and 3.inv()
    val imgBytes = stride * h
    val fileSize = 54 + imgBytes

    val hdr = ByteBuffer.allocate(54).order(ByteOrder.LITTLE_ENDIAN)
    hdr.put('B'.code.toByte())
    hdr.put('M'.code.toByte())
    hdr.putInt(fileSize)
    hdr.putShort(0)
    hdr.putShort(0)
    hdr.putInt(54)
    hdr.putInt(40)
    hdr.putInt(w)
    hdr.putInt(h)
    hdr.putShort(1)
    hdr.putShort(24)
    hdr.putInt(0)
    hdr.putInt(imgBytes)
    hdr.putInt(2835)
    hdr.putInt(2835)
    hdr.putInt(0)
    hdr.putInt(0)

    val out = ByteArrayOutputStream(fileSize + 4096)
    out.write(hdr.array())

    val pixels = IntArray(w)
    val rowBuf = ByteArray(stride)
    for (y in h - 1 downTo 0) {
        bmp.getPixels(pixels, 0, w, 0, y, w, 1)
        for (x in 0 until w) {
            val c = pixels[x]
            val off = x * 3
            rowBuf[off]     = (c and 0xFF).toByte()
            rowBuf[off + 1] = ((c shr 8) and 0xFF).toByte()
            rowBuf[off + 2] = ((c shr 16) and 0xFF).toByte()
        }
        for (p in w * 3 until stride) rowBuf[p] = 0
        out.write(rowBuf)
    }
    return out.toByteArray()
}

