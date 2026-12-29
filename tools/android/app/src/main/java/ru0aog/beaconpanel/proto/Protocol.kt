package ru0aog.beaconpanel.proto

import java.text.SimpleDateFormat
import java.util.Calendar
import java.util.Date
import java.util.Locale
import java.util.TimeZone
import kotlin.math.abs
import kotlin.math.roundToInt

object Protocol {

    const val CMD_STMON_ON  = "STMON 1"
    const val CMD_STMON_OFF = "STMON 0"
    const val CMD_TXSTOP    = "TXSTOP"
    const val CMD_PING      = "PING"

    const val HEARTBEAT_MS = 5000L
    const val RECONNECT_MS = 2000L
    const val BAUD = 115200

    val STATE_NAMES = mapOf(
        0 to "INIT", 1 to "SELF_TEST", 2 to "IDLE", 3 to "WAIT_WINDOW",
        4 to "WAIT_GPS", 5 to "WAIT_SENS", 6 to "TX_PREPARE", 7 to "TX_ACTIVE",
        8 to "TX_STOP", 9 to "ERROR", 10 to "RECOVERY"
    )

    val MODES = listOf(
        "CW", "RTTY", "HELL", "JTTY", "FT8", "WSPR", "AX25", "PSK31", "QRSS",
        "MFSK", "FSQ", "IFKP", "NAVTEX", "CONTESTIA", "DOMINOEX", "OLIVIA",
        "THOR", "SSTV", "WHELL", "RSID"
    )

    val SCHED_MODES = listOf(
        "CW", "RTTY", "HELL", "JTTY", "FT8", "WSPR", "AX25", "PSK31", "QRSS",
        "MFSK", "FSQ", "IFKP", "NAVTEX", "CONTESTIA", "DOMINOEX", "OLIVIA",
        "THOR", "SSTV", "WHELL", "OFF"
    )

    val MACROS = listOf(
        "{CALL}", "{LOC}", "{FREQ}", "{MODE}", "{WPM}",
        "{TIME}", "{DATE}", "{TEMP}", "{RSID}", "{CAR=3}", "{PAUSE=2}", "{REP=2}"
    )

    data class SubmodeOption(val label: String, val param: Int, val rsidCode: Int)

    val SUBMODE_MAP: Map<String, List<SubmodeOption>> = mapOf(
        "SSTV" to listOf(
            SubmodeOption("Robot 36 (36с)", 36, 0),
            SubmodeOption("Robot 72 (72с)", 72, 0),
            SubmodeOption("Robot 8 B/W (8с)", 8, 0),
            SubmodeOption("Robot 12 B/W (12с)", 6, 0),
            SubmodeOption("PD 50 (50с)", 50, 0),
            SubmodeOption("PD 90 (90с)", 90, 0),
            SubmodeOption("PD 120 HD (126с)", 120, 0),
            SubmodeOption("PD 160 (161с)", 160, 0),
            SubmodeOption("PD 180 HD (187с)", 181, 0),
            SubmodeOption("PD 240 HD (248с)", 240, 0),
            SubmodeOption("PD 290 HD (290с)", 290, 0),
            SubmodeOption("Pasokon P3 HD (203с)", 3, 0),
            SubmodeOption("Martin M1 (114с)", 1, 0),
            SubmodeOption("Martin M2 (58с)", 2, 0),
            SubmodeOption("Scottie S1 (110с)", 11, 0),
            SubmodeOption("Scottie S2 (71с)", 12, 0),
            SubmodeOption("Scottie DX (269с)", 76, 0),
            SubmodeOption("Wraase SC2-180 (182с)", 180, 0)
        ),
        "WSPR" to listOf(
            SubmodeOption("20 дБм (100 мВт)", 20, 0),
            SubmodeOption("0 дБм (1 мВт)", 0, 0),
            SubmodeOption("10 дБм (10 мВт)", 10, 0),
            SubmodeOption("13 дБм (20 мВт)", 13, 0),
            SubmodeOption("17 дБм (50 мВт)", 17, 0),
            SubmodeOption("23 дБм (200 мВт)", 23, 0),
            SubmodeOption("27 дБм (500 мВт)", 27, 0),
            SubmodeOption("30 дБм (1 Вт)", 30, 0),
            SubmodeOption("37 дБм (5 Вт)", 37, 0)
        ),
        "FT8" to listOf(
            SubmodeOption("FT8 (8-FSK, 15с)", 8, 0),
            SubmodeOption("FT4 (4-FSK, 7.5с)", 4, 0),
            SubmodeOption("JS8 (FreeText)", 10, 0)
        ),
        "PSK31" to listOf(
            SubmodeOption("BPSK31 (31.25 бод)", 31, 1),
            SubmodeOption("BPSK63 (62.5 бод)", 63, 2),
            SubmodeOption("BPSK125 (125 бод)", 125, 4),
            SubmodeOption("BPSK250 (250 бод)", 250, 126),
            SubmodeOption("BPSK500 (500 бод)", 500, 173),
            SubmodeOption("BPSK1000 (1000 бод)", 1000, 570)
        ),
        "QRSS" to listOf(
            SubmodeOption("QRSS3 (OOK, 3с)", 3, 0),
            SubmodeOption("QRSS6 (OOK, 6с)", 6, 0),
            SubmodeOption("QRSS10 (OOK, 10с)", 10, 0),
            SubmodeOption("DFCW3 (FSK, 3с)", 103, 0),
            SubmodeOption("DFCW6 (FSK, 6с)", 106, 0),
            SubmodeOption("DFCW10 (FSK, 10с)", 110, 0),
            SubmodeOption("FSKCW3 (FSK, 3с)", 203, 0),
            SubmodeOption("FSKCW6 (FSK, 6с)", 206, 0),
            SubmodeOption("FSKCW10 (FSK, 10с)", 210, 0)
        ),
        "AX25" to listOf(
            SubmodeOption("AFSK AX.25 300bd", 300, 35),
            SubmodeOption("AFSK AX.25 600bd", 600, 0),
            SubmodeOption("AFSK AX.25 1200bd", 1200, 36),
            SubmodeOption("AFSK AX.25 2400bd", 2400, 0),
            SubmodeOption("FSK G3RUH 4800bd", 94800, 0),
            SubmodeOption("Manchester 1200bd", 81200, 0),
            SubmodeOption("Manchester 2400bd", 82400, 0),
            SubmodeOption("Manchester 3600bd", 83600, 0)
        ),
        "FSQ" to listOf(
            SubmodeOption("FSQ-4.5", 45, 0),
            SubmodeOption("FSQ-1.5", 15, 0),
            SubmodeOption("FSQ-2", 20, 0),
            SubmodeOption("FSQ-3", 30, 0),
            SubmodeOption("FSQ-6", 60, 0)
        ),
        "IFKP" to listOf(
            SubmodeOption("IFKP 1.0", 10, 1171),
            SubmodeOption("IFKP 0.5", 5, 1171),
            SubmodeOption("IFKP 2.0", 20, 1171)
        ),
        "THOR" to listOf(
            SubmodeOption("THOR 11 (10.8 бод)", 11, 143),
            SubmodeOption("THOR Micro (2 бод)", 2, 693),
            SubmodeOption("THOR 4 (3.9 бод)", 4, 136),
            SubmodeOption("THOR 5 (5.4 бод)", 5, 139),
            SubmodeOption("THOR 8 (7.8 бод)", 8, 137),
            SubmodeOption("THOR 16 (15.6 бод)", 16, 138),
            SubmodeOption("THOR 22 (21.5 бод)", 22, 145),
            SubmodeOption("THOR 25x4 (25 бод)", 25, 639),
            SubmodeOption("THOR 50x1 (50 бод)", 50, 649),
            SubmodeOption("THOR 50x2 (50 бод)", 52, 653),
            SubmodeOption("THOR 100 (100 бод)", 100, 658)
        ),
        "DOMINOEX" to listOf(
            SubmodeOption("EX 8", 8, 86),
            SubmodeOption("EX 4", 4, 84),
            SubmodeOption("EX 5", 5, 85),
            SubmodeOption("EX 11", 11, 87),
            SubmodeOption("EX 16", 16, 88),
            SubmodeOption("EX 22", 22, 90)
        ),
        "MFSK" to listOf(
            SubmodeOption("MFSK-16", 16, 57),
            SubmodeOption("MFSK-4", 4, 0),
            SubmodeOption("MFSK-8", 8, 60),
            SubmodeOption("MFSK-11", 11, 148),
            SubmodeOption("MFSK-22", 22, 152),
            SubmodeOption("MFSK-31", 31, 687),
            SubmodeOption("MFSK-32", 32, 147),
            SubmodeOption("MFSK-64", 64, 620),
            SubmodeOption("MFSK-128", 128, 625)
        ),
        "OLIVIA" to listOf(
            SubmodeOption("8/250", 80250, 69),
            SubmodeOption("4/125", 40125, 203),
            SubmodeOption("4/250", 40250, 75),
            SubmodeOption("8/500", 80500, 72),
            SubmodeOption("16/500", 160500, 70),
            SubmodeOption("16/1000", 161000, 73),
            SubmodeOption("32/1000", 321000, 71)
        ),
        "CONTESTIA" to listOf(
            SubmodeOption("8/250", 80250, 49),
            SubmodeOption("4/125", 40125, 204),
            SubmodeOption("4/250", 40250, 55),
            SubmodeOption("8/500", 80500, 52),
            SubmodeOption("16/500", 160500, 50),
            SubmodeOption("16/1000", 161000, 53),
            SubmodeOption("32/1000", 321000, 51)
        )
    )

    val RSID_NAMES = linkedMapOf(
        1 to "BPSK31", 2 to "BPSK63", 4 to "BPSK125", 126 to "BPSK250",
        173 to "BPSK500", 570 to "BPSK1000", 26 to "CW",
        35 to "PACKET 300", 36 to "PACKET 1200",
        39 to "RTTY45", 40 to "RTTY50", 41 to "RTTY75",
        81 to "SSTV", 104 to "FELD_HELL",
        69 to "OLIVIA 8/250", 49 to "CONTESTIA 8/250",
        57 to "MFSK16", 143 to "THOR 11", 145 to "THOR 22",
        86 to "DOMINOEX 8", 1171 to "IFKP"
    )

    val CW_WPM_PRESETS = listOf("12", "15", "18", "20", "25", "30", "35", "40")
    val RTTY_BAUD_PRESETS = listOf("45.45", "50", "75", "100", "110", "150", "300")
    val RTTY_SHIFT_PRESETS = listOf("170", "850", "200", "425", "450")

    fun defaultRttyShiftForBaud(baudStr: String): String {
        val b = baudStr.replace(",", ".").toDoubleOrNull() ?: 45.45
        return if (b >= 70.0) "850" else "170"
    }

    val WHELL_PRESETS = listOf(
        SubmodeOption("7×14: 50 Гц, 50 мс", 5050, 0),
        SubmodeOption("7×14: 25 Гц, 30 мс", 2530, 0),
        SubmodeOption("16×24: 30 Гц, 30 мс", 103030, 0),
        SubmodeOption("16×24: 50 Гц, 40 мс", 105040, 0)
    )

    fun rsidCodeFor(mode: String, paramStr: String, submode: SubmodeOption?): Int {
        if (submode != null) return submode.rsidCode
        return when (mode) {
            "CW" -> 26
            "HELL" -> 104
            "SSTV" -> 81
            "RTTY" -> {
                val b = paramStr.replace(",", ".").toDoubleOrNull() ?: 45.45
                when {
                    abs(b - 45.45) < 0.5 -> 39
                    abs(b - 50.0) < 0.5 -> 40
                    abs(b - 75.0) < 0.5 -> 41
                    else -> 0
                }
            }
            else -> 0
        }
    }

    fun buildSetTimeUtc(): String {
        val tz = TimeZone.getTimeZone("UTC")
        val cal = Calendar.getInstance(tz)
        val sdf = SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).apply { timeZone = tz }
        val dowIso = when (cal.get(Calendar.DAY_OF_WEEK)) {
            Calendar.MONDAY -> 1
            Calendar.TUESDAY -> 2
            Calendar.WEDNESDAY -> 3
            Calendar.THURSDAY -> 4
            Calendar.FRIDAY -> 5
            Calendar.SATURDAY -> 6
            else -> 7
        }
        return "SETTIME ${sdf.format(Date())} $dowIso"
    }

    data class StReport(
        val state: Int,
        val mode: String?,
        val freq: Long?,
        val waitStr: String?,
        val symIdx: Int?,
        val symTotal: Int?,
        val ch: Char?
    )

    private val ST_RE = Regex(
        """\[ST\]\s+state=(\d+)(?:\s+mode=(\S+))?(?:\s+freq=(\d+))?(?:\s+wait=(\d{2}:\d{2}))?(?:\s+sym=(\d+)/(\d+))?(?:\s+ch=U\+([0-9A-Fa-f]{4,6}))?"""
    )

    fun parseSt(line: String): StReport? {
        val m = ST_RE.find(line) ?: return null
        val cp = m.groupValues[7].takeIf { it.isNotEmpty() }?.toIntOrNull(16)
        return StReport(
            state    = m.groupValues[1].toInt(),
            mode     = m.groupValues[2].ifEmpty { null },
            freq     = m.groupValues[3].toLongOrNull(),
            waitStr  = m.groupValues[4].ifEmpty { null },
            symIdx   = m.groupValues[5].toIntOrNull(),
            symTotal = m.groupValues[6].toIntOrNull(),
            ch       = if (cp != null && cp > 0) cp.toChar() else null
        )
    }

    fun buildTxCommand(
        mode: String,
        freqHz: Long,
        paramStr: String,
        submode: SubmodeOption?,
        rttyShiftHz: Int,
        rttyInvert: Boolean,
        sstvSlot: Int,
        text: String
    ): String {
        val cleanText = text.trim()
        if (mode == "RTTY") {
            val baudX100 = ((paramStr.replace(",", ".").toDoubleOrNull() ?: 45.45) * 100.0).roundToInt()
            val absShift = abs(rttyShiftHz).let { if (it == 0) 170 else it }
            val signedShift = if (rttyInvert) -absShift else absShift
            return "RTTYTX $freqHz $baudX100 $signedShift $cleanText"
        }
        val parts = mutableListOf("GTX", mode, freqHz.toString())
        when {
            submode != null -> parts.add(submode.param.toString())
            mode == "CW" || mode == "RSID" -> {
                val p = paramStr.toIntOrNull()
                if (p != null) parts.add(p.toString())
            }
        }
        if (mode == "SSTV") {
            val noPrefix = cleanText.replace(Regex("^#[0-3]\\s*"), "").trim()
            parts.add(if (noPrefix.isNotEmpty()) "#$sstvSlot $noPrefix" else "#$sstvSlot")
        } else if (cleanText.isNotEmpty()) {
            parts.add(cleanText)
        }
        return parts.joinToString(" ")
    }

    // ---- Модели и парсеры TX.TXT ----

    data class TaskItem(
        val active: Boolean = true,
        val isNext: Boolean = false,
        val mode: String = "CW",
        val days: String = "DAILY",
        val start: String = "00:00",
        val end: String = "23:59",
        val interval: String = "S60",
        val freq: String = "14065000",
        val param: String = "20",
        val baud: String = "45.45",
        val shift: String = "170",
        val msg: String = ""
    )

    data class TxFileData(
        val call: String = "RU0AOG",
        val qth: String = "NO66AA",
        val msg: String = "VVV DE {CALL}/B {LOC} {TEMP}",
        val tasks: List<TaskItem> = emptyList()
    )

    fun parseTxTxt(lines: List<String>): TxFileData {
        var call = "RU0AOG"
        var qth = "NO66AA"
        var msg = "VVV DE {CALL}/B {LOC} {TEMP}"
        val out = mutableListOf<TaskItem>()

        for (raw in lines) {
            val s = raw.trim()
            if (s.isEmpty() || s.startsWith(";") || s.startsWith("#")) continue
            when {
                s.startsWith("[CALL]=", true) -> call = s.substring(7).trim()
                s.startsWith("[QTH]=", true)  -> qth = s.substring(6).trim()
                s.startsWith("[MSG]=", true)  -> msg = s.substring(6).trim()
                Regex("""^\[TASK_\d{2}\]\s*=""", RegexOption.IGNORE_CASE).containsMatchIn(s) -> {
                    val value = s.substringAfter("=").trim()
                    val head = value.substringBefore("|").trim()
                    val customMsg = if ("|" in value) value.substringAfter("|").trim() else ""
                    val parts = head.split(",").map { it.trim() }
                    if (parts.size < 6) continue
                    val mRaw = parts[0].uppercase()
                    val active = mRaw != "OFF"
                    val (mode, forcedP) = when {
                        !active -> "CW" to null
                        mRaw == "MFSK16" -> "MFSK" to null
                        mRaw == "FT4" -> "FT8" to "4"
                        mRaw == "JS8" -> "FT8" to "10"
                        mRaw == "DFCW" -> "QRSS" to "103"
                        mRaw == "FSKCW" -> "QRSS" to "203"
                        else -> mRaw to null
                    }
                    val isNext = parts[1].uppercase() in listOf("NEXT", "CHAIN")
                    var pVal = parts.getOrNull(6)?.takeIf { it.isNotEmpty() } ?: (forcedP ?: "0")
                    var bVal = parts.getOrNull(7)?.takeIf { it.isNotEmpty() } ?: "45.45"
                    var shVal = parts.getOrNull(8)?.takeIf { it.isNotEmpty() } ?: "170"
                    if (mode == "RTTY" && parts.size == 8 && pVal in listOf("45", "4545", "50", "5000", "75", "7500", "100", "10000", "110", "150", "300")) {
                        shVal = bVal
                        bVal = if (pVal in listOf("45", "4545")) "45.45" else ((pVal.toIntOrNull()?.let { if (it >= 1000) it / 100 else it } ?: 45).toString())
                        pVal = "0"
                    }
                    out.add(
                        TaskItem(
                            active = active,
                            isNext = isNext,
                            mode = if (mode in SCHED_MODES) mode else "CW",
                            days = if (isNext) "NEXT" else parts[1].ifEmpty { "DAILY" },
                            start = parts[2].ifEmpty { "00:00" },
                            end = parts[3].ifEmpty { "23:59" },
                            interval = parts[4].ifEmpty { if (isNext) "S5" else "S60" },
                            freq = parts[5].ifEmpty { "14065000" },
                            param = pVal,
                            baud = bVal,
                            shift = shVal,
                            msg = customMsg
                        )
                    )
                }
            }
        }
        return TxFileData(call, qth, msg, out)
    }

    fun buildTxWriteCommands(data: TxFileData): List<String> {
        val cmds = mutableListOf(
            "GTXWRITE",
            "<<TX_BEGIN>>",
            "; Расписание передач RP2040_CW_Beacon",
            "[CALL]=${data.call.trim().ifEmpty { "RU0AOG" }}",
            "[QTH]=${data.qth.trim().ifEmpty { "NO66AA" }}",
            "[MSG]=${data.msg.trim().ifEmpty { "DE {CALL}/B {LOC}" }}"
        )
        data.tasks.take(32).forEachIndexed { idx, t ->
            val modeOut = if (t.active) t.mode else "OFF"
            val daysOut = if (t.isNext && idx > 0) "NEXT" else t.days.ifEmpty { "DAILY" }
            val row = mutableListOf(modeOut, daysOut, t.start, t.end, t.interval, t.freq)
            if (t.mode == "RTTY") {
                row.addAll(listOf(t.param.ifEmpty { "0" }, t.baud.ifEmpty { "45.45" }, t.shift.ifEmpty { "170" }))
            } else if (t.mode == "WSPR" || (t.param.isNotEmpty() && t.param != "0")) {
                row.add(t.param.ifEmpty { "20" })
            }
            val base = "[TASK_${idx.toString().padStart(2, '0')}]=${row.joinToString(",")}"
            cmds.add(if (t.msg.isNotBlank()) "$base | ${t.msg.trim()}" else base)
        }
        cmds.add("<<TX_END>>")
        return cmds
    }

    // ---- Модели и парсеры SET.TXT ----

    data class SetParamDef(
        val tag: String,
        val title: String,
        val defaultVal: String,
        val isPin: Boolean = false,
        val choices: List<String>? = null
    )

    val PIN_CHOICES = listOf("-1") + (0..29).map { it.toString() }
    val INV_CHOICES = listOf("0", "1")
    val PWR_CHOICES = listOf("0", "1", "2")

    val SET_GROUPS: List<Pair<String, List<SetParamDef>>> = listOf(
        "ВЧ-выход, индикация и датчики" to listOf(
            SetParamDef("VFO", "Активный генератор (AUTO / DDS / SI5351)", "AUTO", false, listOf("AUTO", "DDS", "SI5351")),
            SetParamDef("PIN_FREQ_OUT", "ВЧ-выход DDS (21/23/24/25=GPOUT, прочие=PIO)", "21", true, PIN_CHOICES),
            SetParamDef("SI5351_CLK_OUT", "Выход Si5351 (0=CLK0, 1=CLK1, 2=CLK2)", "0", false, listOf("0", "1", "2")),
            SetParamDef("PIN_RGB", "Адресный RGB WS2812 (-1 = выкл)", "16", true, PIN_CHOICES),
            SetParamDef("PIN_LED", "Внешний светодиод TX (-1 = выкл)", "25", true, PIN_CHOICES),
            SetParamDef("LED_INV", "Полярность индикатора TX (0=HIGH, 1=LOW)", "0", false, INV_CHOICES),
            SetParamDef("PIN_MODE_SW", "Тумблер режима Маяк / CW-TX на GND", "22", true, PIN_CHOICES),
            SetParamDef("PIN_1WIRE", "Датчик температуры 1-Wire (DS18B20)", "6", true, PIN_CHOICES),
            SetParamDef("PIN_BT_RX", "Bluetooth JDY-33: UART RX (-1 = выкл)", "-1", true, PIN_CHOICES),
            SetParamDef("PIN_BT_TX", "Bluetooth JDY-33: UART TX (-1 = выкл)", "-1", true, PIN_CHOICES),
            SetParamDef("REVERSE", "Глобальный реверс тонов (0/1)", "0", false, INV_CHOICES)
        ),
        "Усилитель мощности и питание модулей" to listOf(
            SetParamDef("PIN_AMP_ACT", "Управление УМ / PTT (активен при TX)", "10", true, PIN_CHOICES),
            SetParamDef("PWR_INV", "Полярность ключей питания и УМ (0=HIGH, 1=LOW)", "0", false, INV_CHOICES),
            SetParamDef("PIN_PWR_SI", "Ключ питания Si5351", "-1", true, PIN_CHOICES),
            SetParamDef("PWR_SI_MODE", "Режим питания Si5351 (0=выкл, 1=авто, 2=вкл)", "1", false, PWR_CHOICES),
            SetParamDef("PIN_PWR_DS", "Ключ питания часов DS3231", "-1", true, PIN_CHOICES),
            SetParamDef("PWR_DS_MODE", "Режим питания DS3231 (0=выкл, 1=авто, 2=вкл)", "1", false, PWR_CHOICES),
            SetParamDef("PIN_PWR_BM", "Питание термодатчика DS18B20", "-1", true, PIN_CHOICES),
            SetParamDef("PWR_BM_MODE", "Режим питания DS18B20 (0=выкл, 1=авто, 2=вкл)", "1", false, PWR_CHOICES)
        ),
        "Телеграфный ключ и самоконтроль" to listOf(
            SetParamDef("PIN_KEY_DIT", "Педаль «точка» / прямой ключ (на GND)", "2", true, PIN_CHOICES),
            SetParamDef("PIN_KEY_DAH", "Педаль «тире» (на GND)", "3", true, PIN_CHOICES),
            SetParamDef("PIN_KEY_SPEED", "Потенциометр WPM (ADC 26..28)", "-1", true, listOf("-1", "26", "27", "28")),
            SetParamDef("PIN_KEY_TONE", "Пищалка самоконтроля (PWM)", "15", true, PIN_CHOICES),
            SetParamDef("KEY_MODE", "Режим ключа (0=off,1=IamA,2=IamB,3=Str,4=Bug,5=Ult,6=Pln)", "2", false, listOf("0", "1", "2", "3", "4", "5", "6")),
            SetParamDef("KEY_WPM", "Скорость ключа по умолчанию (5..60 WPM)", "20"),
            SetParamDef("KEY_TONE_HZ", "Тон самоконтроля (Гц)", "700"),
            SetParamDef("KEY_FREQ", "Рабочая частота ключа, Гц (0 = последняя CW)", "0")
        ),
        "Коммутация реле ФНЧ / ДПФ" to listOf(
            SetParamDef("PIN_SUBBAND_1", "Пин поддиапазона 1 (f <= F1)", "11", true, PIN_CHOICES),
            SetParamDef("PIN_SUBBAND_2", "Пин поддиапазона 2 (F1 < f <= F2)", "12", true, PIN_CHOICES),
            SetParamDef("PIN_SUBBAND_3", "Пин поддиапазона 3 (F2 < f <= F3)", "13", true, PIN_CHOICES),
            SetParamDef("PIN_SUBBAND_4", "Пин поддиапазона 4 (f > F3)", "14", true, PIN_CHOICES),
            SetParamDef("SUBBAND_BIN", "Кодирование (0=1 из 4, 1=двоичный 1..4)", "0", false, INV_CHOICES),
            SetParamDef("SUBBAND_INV", "Уровень реле (0=HIGH, 1=LOW)", "0", false, INV_CHOICES),
            SetParamDef("SUBBAND_F1", "Граница 1 -> 2, Гц", "4000000"),
            SetParamDef("SUBBAND_F2", "Граница 2 -> 3, Гц", "11000000"),
            SetParamDef("SUBBAND_F3", "Граница 3 -> 4, Гц", "22000000")
        ),
        "Энкодер, Si5351 и коррекция генераторов" to listOf(
            SetParamDef("PIN_ENC_A", "Валкодер: фаза A", "18", true, PIN_CHOICES),
            SetParamDef("PIN_ENC_B", "Валкодер: фаза B", "19", true, PIN_CHOICES),
            SetParamDef("PIN_ENC_BTN", "Валкодер: кнопка (на GND)", "20", true, PIN_CHOICES),
            SetParamDef("ENC_DIV", "Делитель валкодера (4=мех, 32..128=оптич.)", "4", false, listOf("1", "2", "4", "8", "16", "32", "64", "128", "256")),
            SetParamDef("SI5351_XTAL", "Кварц Si5351, Гц (25000000 или 27000000)", "25000000", false, listOf("25000000", "27000000")),
            SetParamDef("SI5351_PPB", "Коррекция частоты Si5351 (ppb, +/-)", "0"),
            SetParamDef("XOSC_PPB", "Коррекция кварца RP2040 XOSC (ppb, +/-)", "0"),
            SetParamDef("APRS_FREQ", "Частота АПРС / KISS TNC, Гц (144800000=УКВ)", "144800000"),
            SetParamDef("APRS_BAUD", "Скорость АПРС / KISS TNC (1200=УКВ, 300=КВ)", "1200", false, listOf("1200", "300", "600", "2400"))
        )

    )

    data class SetFileData(
        val values: Map<String, String> = emptyMap(),
        val sysUsed: Map<Int, String> = emptyMap(),
        val extraLines: List<String> = emptyList()
    )

    fun parseSetTxt(lines: List<String>): SetFileData {
        val known = SET_GROUPS.flatMap { it.second }.associateBy { it.tag }
        val vals = known.mapValues { it.value.defaultVal }.toMutableMap()
        val sysUsed = mutableMapOf<Int, MutableList<String>>()
        val extras = mutableListOf<String>()

        for (raw in lines) {
            val s = raw.trim()
            if (s.isEmpty()) continue
            if (s.startsWith(";SYS_USED=")) {
                val payload = s.removePrefix(";SYS_USED=").trim()
                for (item in payload.split(",")) {
                    if (":" !in item) continue
                    val p = item.substringBefore(":").trim().toIntOrNull() ?: continue
                    val dev = item.substringAfter(":").trim()
                    val list = sysUsed.getOrPut(p) { mutableListOf() }
                    if (dev.isNotEmpty() && dev !in list) list.add(dev)
                }
                continue
            }
            if (s.startsWith(";") || s.startsWith("#")) continue
            val m = Regex("""^\[([A-Za-z0-9_]+)\]\s*=\s*(.*)$""").find(s) ?: continue
            val tag = m.groupValues[1].uppercase()
            val v = m.groupValues[2].trim()
            if (tag in listOf("LED_ENABLE", "RGB_ENABLE")) {
                if (v == "0") vals["PIN_RGB"] = "-1"
                continue
            }
            if (tag in known) {
                vals[tag] = v
            } else {
                extras.add("[$tag]=$v")
            }
        }
        return SetFileData(
            values = vals,
            sysUsed = sysUsed.mapValues { it.value.joinToString(", ") },
            extraLines = extras
        )
    }

    fun findPinConflicts(data: SetFileData): List<String> {
        val used = data.sysUsed.mapValues { "Устройство (${it.value})" }.toMutableMap()
        val conflicts = mutableListOf<String>()
        for ((_, items) in SET_GROUPS) {
            for (def in items) {
                if (!def.isPin) continue
                val p = data.values[def.tag]?.toIntOrNull() ?: continue
                if (p < 0) continue
                val prev = used[p]
                if (prev != null) {
                    conflicts.add("GPIO $p: $prev и [${def.tag}]")
                } else {
                    used[p] = "[${def.tag}]"
                }
            }
        }
        return conflicts
    }

    fun buildSetWriteCommands(data: SetFileData): List<String> {
        val dflts = SET_GROUPS.flatMap { it.second }.associate { it.tag to it.defaultVal }
        val extraMap = linkedMapOf<String, String>()
        val otherExtras = mutableListOf<String>()
        for (ln in data.extraLines) {
            val m = Regex("""^\[([A-Za-z0-9_]+)\]\s*=\s*(.*)$""").find(ln.trim())
            if (m != null) {
                extraMap[m.groupValues[1].uppercase()] = m.groupValues[2].trim()
            } else {
                otherExtras.add(ln)
            }
        }

        fun getV(tag: String, fallback: String): String {
            val fromUi = data.values[tag]?.trim()?.takeIf { it.isNotEmpty() }
            if (fromUi != null) {
                extraMap.remove(tag)
                return fromUi
            }
            return extraMap.remove(tag) ?: dflts[tag] ?: fallback
        }

        val blocks = listOf(
            Triple(
                "1. ВЧ-тракт, синтезатор и калибровка",
                "; VFO: AUTO | DDS | SI5351; PIN_FREQ_OUT: 21/23/24/25=GPOUT, иные=PIO, -1=выкл",
                listOf(
                    "VFO" to getV("VFO", "AUTO"),
                    "PIN_FREQ_OUT" to getV("PIN_FREQ_OUT", "5"),
                    "SI5351_CLK_OUT" to getV("SI5351_CLK_OUT", "0"),
                    "SI5351_XTAL" to getV("SI5351_XTAL", "25000000"),
                    "SI5351_PPB" to getV("SI5351_PPB", "0"),
                    "XOSC_PPB" to getV("XOSC_PPB", "0"),
                    "REVERSE" to getV("REVERSE", "0"),
                    "FREQ_PANEL" to getV("FREQ_PANEL", "14065000"),
                    "PDDS_CLEAN_SNAP" to getV("PDDS_CLEAN_SNAP", "1"),
                    "PDDS_SNAP_RANGE" to getV("PDDS_SNAP_RANGE", "500")
                )
            ),
            Triple(
                "2. Усилитель мощности и ключи питания",
                "; PWR_*_MODE: 0=выкл, 1=авто по требованию, 2=всегда вкл; PWR_INV: 0=HIGH, 1=LOW",
                listOf(
                    "PIN_AMP_ACT" to getV("PIN_AMP_ACT", "-1"),
                    "PWR_INV" to getV("PWR_INV", "0"),
                    "PIN_PWR_SI" to getV("PIN_PWR_SI", "-1"),
                    "PWR_SI_MODE" to getV("PWR_SI_MODE", "1"),
                    "PIN_PWR_DS" to getV("PIN_PWR_DS", "-1"),
                    "PWR_DS_MODE" to getV("PWR_DS_MODE", "1"),
                    "PIN_PWR_BM" to getV("PIN_PWR_BM", "-1"),
                    "PWR_BM_MODE" to getV("PWR_BM_MODE", "1"),
                    "PIN_PWR_GPS" to getV("PIN_PWR_GPS", "-1"),
                    "PWR_GPS_MODE" to getV("PWR_GPS_MODE", "1")
                )
            ),
            Triple(
                "3. Коммутация поддиапазонов ФНЧ / ДПФ",
                "; SUBBAND_BIN: 0=1 из 4, 1=двоичный 1..4; SUBBAND_INV: 0=HIGH, 1=LOW",
                listOf(
                    "PIN_SUBBAND_1" to getV("PIN_SUBBAND_1", "-1"),
                    "PIN_SUBBAND_2" to getV("PIN_SUBBAND_2", "-1"),
                    "PIN_SUBBAND_3" to getV("PIN_SUBBAND_3", "-1"),
                    "PIN_SUBBAND_4" to getV("PIN_SUBBAND_4", "-1"),
                    "SUBBAND_BIN" to getV("SUBBAND_BIN", "0"),
                    "SUBBAND_INV" to getV("SUBBAND_INV", "0"),
                    "SUBBAND_F1" to getV("SUBBAND_F1", "4000000"),
                    "SUBBAND_F2" to getV("SUBBAND_F2", "11000000"),
                    "SUBBAND_F3" to getV("SUBBAND_F3", "22000000")
                )
            ),
            Triple(
                "4. Датчики, GPS и Bluetooth (JDY-33)",
                null,
                listOf(
                    "PIN_1WIRE" to getV("PIN_1WIRE", "-1"),
                    "PIN_GPS_RX" to getV("PIN_GPS_RX", "-1"),
                    "PIN_GPS_PPS" to getV("PIN_GPS_PPS", "-1"),
                    "PIN_BT_RX" to getV("PIN_BT_RX", "-1"),
                    "PIN_BT_TX" to getV("PIN_BT_TX", "-1")
                )
            ),
            Triple(
                "5. Индикация, тумблер и валкодер",
                "; PIN_RGB: 16=RP2040-Zero, 23=YD-RP2040, -1=выкл; ENC_DIV: 4=мех, 32..128=оптический",
                listOf(
                    "PIN_RGB" to getV("PIN_RGB", "23"),
                    "PIN_LED" to getV("PIN_LED", "25"),
                    "LED_INV" to getV("LED_INV", "0"),
                    "PIN_MODE_SW" to getV("PIN_MODE_SW", "-1"),
                    "PIN_ENC_A" to getV("PIN_ENC_A", "-1"),
                    "PIN_ENC_B" to getV("PIN_ENC_B", "-1"),
                    "PIN_ENC_BTN" to getV("PIN_ENC_BTN", "-1"),
                    "ENC_DIV" to getV("ENC_DIV", "4")
                )
            ),
            Triple(
                "6. Внешний телеграфный ключ",
                "; KEY_MODE: 0=off, 1=iambicA, 2=iambicB, 3=straight, 4=bug, 5=ultimatic, 6=plain",
                listOf(
                    "PIN_KEY_DIT" to getV("PIN_KEY_DIT", "-1"),
                    "PIN_KEY_DAH" to getV("PIN_KEY_DAH", "-1"),
                    "PIN_KEY_SPEED" to getV("PIN_KEY_SPEED", "-1"),
                    "PIN_KEY_TONE" to getV("PIN_KEY_TONE", "-1"),
                    "KEY_MODE" to getV("KEY_MODE", "1"),
                    "KEY_WPM" to getV("KEY_WPM", "20"),
                    "KEY_WPM_MIN" to getV("KEY_WPM_MIN", "10"),
                    "KEY_WPM_MAX" to getV("KEY_WPM_MAX", "40"),
                    "KEY_WEIGHT" to getV("KEY_WEIGHT", "100"),
                    "KEY_TONE_HZ" to getV("KEY_TONE_HZ", "700"),
                    "KEY_WD_S" to getV("KEY_WD_S", "60"),
                    "KEY_FREQ" to getV("KEY_FREQ", "0")
                )
            ),
            Triple(
                "7. Система и AX.25 / APRS",
                "; APRS_FREQ: частота АПРС / KISS TNC, Гц (144800000=УКВ, 10147600=КВ); APRS_BAUD: 1200 или 300",
                listOf(
                    "SCAN_EXCLUDE" to getV("SCAN_EXCLUDE", "16,25"),
                    "LOG_FORMAT" to getV("LOG_FORMAT", "0"),
                    "DEBUG" to getV("DEBUG", "1"),
                    "APRS_FREQ" to getV("APRS_FREQ", "144800000"),
                    "APRS_BAUD" to getV("APRS_BAUD", "1200"),
                    "AX25_DEST_CALL" to getV("AX25_DEST_CALL", "APRS"),
                    "AX25_DEST_SSID" to getV("AX25_DEST_SSID", "0"),
                    "AX25_INVERT" to getV("AX25_INVERT", "0")
                )
            )
        )

        val cmds = mutableListOf(
            "GSETWRITE",
            "<<SET_BEGIN>>",
            "; RP2040_CW_Beacon — конфигурация оборудования (SET.TXT)"
        )
        for ((title, hint, pairs) in blocks) {
            cmds.add("")
            cmds.add(";=== $title ===")
            if (hint != null) cmds.add(hint)
            for ((k, v) in pairs) {
                cmds.add("[$k]=$v")
            }
        }
        if (extraMap.isNotEmpty() || otherExtras.isNotEmpty()) {
            cmds.add("")
            cmds.add(";=== Прочие параметры ===")
            for ((k, v) in extraMap) {
                cmds.add("[$k]=$v")
            }
            cmds.addAll(otherExtras)
        }
        cmds.add("<<SET_END>>")
        return cmds
    }

}

