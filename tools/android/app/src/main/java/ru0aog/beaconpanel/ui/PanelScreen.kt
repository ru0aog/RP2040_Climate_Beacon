package ru0aog.beaconpanel.ui

import android.content.ComponentName
import android.content.Context
import android.content.Intent
import android.provider.Settings
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import ru0aog.beaconpanel.proto.Protocol


data class PanelState(
    val connected: Boolean = false,
    val linkLabel: String = "ОТКЛ",
    val sysMode: String = "BEACON",
    val aprsPaused: Boolean = false,
    val lampOn: Boolean = false,
    val rawState: Int? = null,
    val revOn: Boolean = false,
    val txLoopOn: Boolean = false,
    val beaconFreq: String? = null,
    val pendingCmd: String? = null,
    val rsidSeenTx: Boolean = false,
    val loopCmd: String? = null,
    val statusText: String = "—",
    val stInfo: String = "—",
    val progValue: Int = 0,
    val progMax: Int = 100,
    val txEcho: String = "",
    val txLastSymIdx: Int? = null,
    val rtcTime: String = "—",
    val gpsInfo: String = "—",
    val bannerMsg: String = "",
    val schedLines: List<String> = emptyList(),
    val statsLines: List<String> = emptyList(),
    val txData: Protocol.TxFileData = Protocol.TxFileData(),
    val setData: Protocol.SetFileData = Protocol.SetFileData(),
    // Сохраняемое состояние вкладки «Эфир»
    val airFreq: String = "14075000",
    val airMode: String = "CW",
    val airParam: String = "20",
    val airSubLabel: String? = null,
    val airRttyShift: String = "170",
    val airRttyInv: Boolean = false,
    val airSstvSlot: Int = 0,
    val airUseRsid: Boolean = false,
    val airText: String = "VVV DE {CALL}/B {LOC}"
)

@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun PanelScreen(
    state: PanelState,
    btDevices: List<Pair<String, String>>,
    onRefreshBt: () -> Unit,
    onConnectBt: (mac: String, name: String) -> Unit,
    onDisconnectBt: () -> Unit,
    onSend: (String) -> Unit,
    onSendPhoneGps: () -> Unit,
    onUploadPic: suspend (slot: Int, bmpBytes: ByteArray, onProgress: (Int) -> Unit) -> Result<Int>,
    onDownloadPic: suspend (slot: Int, onProgress: (Int) -> Unit) -> Result<ByteArray>,
    onStartTx: (rsidCmd: String?, mainCmd: String, isLoop: Boolean) -> Unit,
    onStopTx: () -> Unit,
    onToggleRev: () -> Unit,
    onSetSysMode: (String) -> Unit,
    onSetKeyFreq: (String) -> Unit,
    onAirChange: (PanelState) -> Unit,
    onTxDataChange: (Protocol.TxFileData) -> Unit,
    onWriteTx: (Protocol.TxFileData) -> Unit,
    onSetDataChange: (Protocol.SetFileData) -> Unit,
    onWriteSet: (Protocol.SetFileData) -> Unit
) {
    val ctx = LocalContext.current
    var selectedTab by remember { mutableIntStateOf(0) }
    var showBtDialog by remember { mutableStateOf(false) }
    val tabs = listOf("Эфир", "Расписание", "Настройки", "SSTV / Статус")

    if (showBtDialog) {
        AlertDialog(
            onDismissRequest = { showBtDialog = false },
            title = { Text("Bluetooth (JDY-33 SPP)", fontSize = 16.sp, fontWeight = FontWeight.Bold) },
            text = {
                Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
                    Text(
                        text = if (btDevices.isEmpty())
                            "Нет сопряжённых BT-устройств. Сначала выполните сопряжение JDY-33 в настройках Bluetooth телефона."
                        else
                            "Выберите модуль Bluetooth маяка:",
                        fontSize = 13.sp
                    )
                    btDevices.forEach { (name, mac) ->
                        OutlinedButton(
                            onClick = {
                                showBtDialog = false
                                onConnectBt(mac, name)
                            },
                            modifier = Modifier.fillMaxWidth()
                        ) {
                            Text("$name ($mac)", maxLines = 1)
                        }
                    }
                }
            },
            confirmButton = {
                TextButton(onClick = {
                    showBtDialog = false
                    onDisconnectBt()
                }) { Text("Отключить BT") }
            },
            dismissButton = {
                TextButton(onClick = { showBtDialog = false }) { Text("Закрыть") }
            }
        )
    }

    Scaffold(
        topBar = {
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .background(Color(0xFFF8FAFC))
                    .padding(horizontal = 10.dp, vertical = 6.dp),
                verticalArrangement = Arrangement.spacedBy(4.dp)
            ) {
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(6.dp)
                ) {
                    val lampColor = when {
                        state.aprsPaused -> Color(0xFF0284C7)
                        !state.connected -> Color(0xFF888888)
                        state.lampOn || state.rawState == 7 -> Color(0xFFC00000)
                        state.rawState == 6 || state.rawState == 8 -> Color(0xFFD97706)
                        else -> Color(0xFF00AA00)
                    }
                    val lampText = when {
                        state.aprsPaused -> "APRS KISS"
                        !state.connected -> "OTG / BT"
                        state.lampOn || state.rawState == 7 -> "ON AIR"
                        state.rawState == 6 -> "PREPARE"
                        state.rawState == 8 -> "STOPPING"
                        else -> if (state.linkLabel.startsWith("BT")) "BT READY" else "READY"
                    }
                    Box(
                        Modifier
                            .background(lampColor)
                            .clickable(enabled = !state.connected) { openOtgSettings(ctx) }
                            .padding(horizontal = 8.dp, vertical = 4.dp)
                    ) {
                        Text(lampText, color = Color.White, fontSize = 12.sp, fontWeight = FontWeight.Bold)
                    }
                    OutlinedButton(
                        onClick = {
                            onRefreshBt()
                            showBtDialog = true
                        },
                        contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp),
                        modifier = Modifier.height(28.dp)
                    ) {
                        Text("BT", fontSize = 11.sp, fontWeight = FontWeight.Bold)
                    }
                    Column(Modifier.weight(1f)) {
                        Text(state.statusText, fontSize = 12.sp, fontWeight = FontWeight.SemiBold, maxLines = 1)
                        Text(state.stInfo, fontSize = 11.sp, color = Color.Gray, maxLines = 1)
                    }
                    Button(
                        onClick = onStopTx,
                        colors = ButtonDefaults.buttonColors(containerColor = Color(0xFFB91C1C)),
                        contentPadding = PaddingValues(horizontal = 12.dp, vertical = 4.dp)
                    ) {
                        Text("СТОП", fontWeight = FontWeight.Bold, fontSize = 12.sp)
                    }
                }

                LinearProgressIndicator(
                    progress = { if (state.progMax > 0) state.progValue.toFloat() / state.progMax else 0f },
                    modifier = Modifier.fillMaxWidth().height(4.dp)
                )

                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                    verticalAlignment = Alignment.CenterVertically
                ) {
                    listOf(
                        "BEACON" to "МАЯК",
                        "CW" to "ТЛГ",
                        "APRS" to "АПРС (KISS)"
                    ).forEach { (modeCode, modeTitle) ->
                        FilterChip(
                            selected = (state.sysMode == modeCode),
                            onClick = { onSetSysMode(modeCode) },
                            label = {
                                Text(
                                    modeTitle,
                                    fontSize = 11.sp,
                                    fontWeight = if (state.sysMode == modeCode) FontWeight.Bold else FontWeight.Normal,
                                    maxLines = 1,
                                    softWrap = false
                                )
                            },
                            modifier = Modifier.weight(1f).height(28.dp)
                        )
                    }
                }

                if (state.txEcho.isNotEmpty()) {
                    Text(
                        text = "Передаётся: ${state.txEcho}",
                        fontSize = 13.sp,
                        fontFamily = FontFamily.Monospace,
                        fontWeight = FontWeight.Bold,
                        maxLines = 1
                    )
                } else if (state.bannerMsg.isNotEmpty()) {
                    Text(
                        text = state.bannerMsg,
                        fontSize = 11.sp,
                        color = Color(0xFF1E40AF),
                        maxLines = 1
                    )
                }
            }
        },
        bottomBar = {
            NavigationBar {
                tabs.forEachIndexed { index, title ->
                    NavigationBarItem(
                        selected = selectedTab == index,
                        onClick = {
                            selectedTab = index
                            when (index) {
                                1 -> {
                                    onSend("SCHED")
                                    onSend("GTXREAD")
                                }
                                2 -> onSend("GSETREAD")
                                3 -> onSend("STATS")
                            }
                        },
                        icon = {
                            Text(
                                text = when (index) {
                                    0 -> "📡"
                                    1 -> "📅"
                                    2 -> "⚙️"
                                    else -> "🖼️"
                                },
                                fontSize = 16.sp
                            )
                        },
                        label = { Text(title, fontSize = 11.sp) }
                    )
                }
            }
        }
    ) { innerPadding ->
        Box(modifier = Modifier.fillMaxSize().padding(innerPadding)) {
            when (selectedTab) {
                0 -> AirTab(
                    state = state,
                    onSend = onSend,
                    onSendPhoneGps = onSendPhoneGps,
                    onStartTx = onStartTx,
                    onStopTx = onStopTx,
                    onToggleRev = onToggleRev,
                    onSetKeyFreq = onSetKeyFreq,
                    onAirChange = onAirChange
                )
                1 -> ScheduleTab(
                    schedLines = state.schedLines,
                    txData = state.txData,
                    onTxDataChange = onTxDataChange,
                    onRefreshSched = { onSend("SCHED") },
                    onReadTx = { onSend("GTXREAD") },
                    onWriteTx = onWriteTx
                )
                2 -> SettingsTab(
                    setData = state.setData,
                    onSetDataChange = onSetDataChange,
                    onReadSet = { onSend("GSETREAD") },
                    onWriteSet = onWriteSet
                )
                3 -> SstvAndStatsTab(
                    statsLines = state.statsLines,
                    onRefreshStats = { onSend("STATS") },
                    onUploadPic = onUploadPic,
                    onDownloadPic = onDownloadPic
                )
            }
        }
    }
}

@OptIn(ExperimentalMaterial3Api::class)
@Composable
private fun AirTab(
    state: PanelState,
    onSend: (String) -> Unit,
    onSendPhoneGps: () -> Unit,
    onStartTx: (rsidCmd: String?, mainCmd: String, isLoop: Boolean) -> Unit,
    onStopTx: () -> Unit,
    onToggleRev: () -> Unit,
    onSetKeyFreq: (String) -> Unit,
    onAirChange: (PanelState) -> Unit
) {
    val freq = state.airFreq
    val mode = state.airMode
    val param = state.airParam
    val rttyShift = state.airRttyShift
    val rttyInv = state.airRttyInv
    val sstvSlot = state.airSstvSlot
    val useRsid = state.airUseRsid
    val text = state.airText

    var modeExpanded by remember { mutableStateOf(false) }
    var paramExpanded by remember { mutableStateOf(false) }

    val subList = Protocol.SUBMODE_MAP[mode] ?: if (mode == "WHELL") Protocol.WHELL_PRESETS else emptyList()
    val selectedSub = subList.firstOrNull { it.label == state.airSubLabel } ?: subList.firstOrNull()
    val rsidCode = Protocol.rsidCodeFor(mode, param, selectedSub)
    val canUseRsid = mode != "RSID" && rsidCode > 0

    fun launch(loop: Boolean) {
        val f = freq.toLongOrNull() ?: return
        if (f !in 8000L..256000000L) return
        if (freq != state.beaconFreq) {
            onSend("GFREQ $f")
        }
        val mainCmd = Protocol.buildTxCommand(
            mode = mode,
            freqHz = f,
            paramStr = param,
            submode = selectedSub,
            rttyShiftHz = rttyShift.toIntOrNull() ?: 170,
            rttyInvert = rttyInv,
            sstvSlot = sstvSlot,
            text = text
        )
        val rsidCmd = if (canUseRsid && useRsid && rsidCode > 0) "GTX RSID $f $rsidCode" else null
        onStartTx(rsidCmd, mainCmd, loop)
    }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .verticalScroll(rememberScrollState())
            .padding(12.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp)
    ) {
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
            OutlinedTextField(
                value = freq,
                onValueChange = { v -> onAirChange(state.copy(airFreq = v.filter(Char::isDigit))) },
                label = { Text("Частота, Гц") },
                singleLine = true,
                modifier = Modifier.weight(1f)
            )
            OutlinedButton(
                onClick = { onSetKeyFreq(freq) },
                contentPadding = PaddingValues(horizontal = 12.dp, vertical = 14.dp)
            ) {
                Text("→ Ключ", maxLines = 1, softWrap = false)
            }
        }

        ExposedDropdownMenuBox(expanded = modeExpanded, onExpandedChange = { modeExpanded = it }) {
            OutlinedTextField(
                value = mode,
                onValueChange = {},
                readOnly = true,
                label = { Text("Вид связи (Мода)") },
                singleLine = true,
                modifier = Modifier.menuAnchor().fillMaxWidth()
            )
            ExposedDropdownMenu(expanded = modeExpanded, onDismissRequest = { modeExpanded = false }) {
                Protocol.MODES.forEach { m ->
                    DropdownMenuItem(text = { Text(m) }, onClick = {
                        val subs = Protocol.SUBMODE_MAP[m] ?: if (m == "WHELL") Protocol.WHELL_PRESETS else emptyList()
                        val newSubLabel = subs.firstOrNull()?.label
                        val newParam = if (subs.isNotEmpty()) {
                            subs.first().label
                        } else {
                            when (m) {
                                "CW" -> "20"
                                "RTTY" -> "45.45"
                                "RSID" -> "143"
                                else -> ""
                            }
                        }
                        val newShift = if (m == "RTTY") Protocol.defaultRttyShiftForBaud(newParam) else state.airRttyShift
                        onAirChange(
                            state.copy(
                                airMode = m,
                                airSubLabel = newSubLabel,
                                airParam = newParam,
                                airRttyShift = newShift
                            )
                        )
                        modeExpanded = false
                    })
                }
            }
        }

        if (subList.isNotEmpty()) {
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
                ExposedDropdownMenuBox(
                    expanded = paramExpanded,
                    onExpandedChange = { paramExpanded = it },
                    modifier = Modifier.weight(1f)
                ) {
                    OutlinedTextField(
                        value = selectedSub?.label ?: subList.first().label,
                        onValueChange = {},
                        readOnly = true,
                        label = { Text("Подрежим") },
                        singleLine = true,
                        modifier = Modifier.menuAnchor().fillMaxWidth()
                    )
                    ExposedDropdownMenu(expanded = paramExpanded, onDismissRequest = { paramExpanded = false }) {
                        subList.forEach { opt ->
                            DropdownMenuItem(text = { Text(opt.label) }, onClick = {
                                onAirChange(state.copy(airSubLabel = opt.label, airParam = opt.label))
                                paramExpanded = false
                            })
                        }
                    }
                }
                if (mode == "SSTV") {
                    OutlinedButton(
                        onClick = { onAirChange(state.copy(airSstvSlot = (sstvSlot + 1) % 4)) },
                        contentPadding = PaddingValues(horizontal = 12.dp, vertical = 14.dp)
                    ) { Text("Слот #$sstvSlot", maxLines = 1, softWrap = false) }
                }
            }
        } else if (mode == "RTTY") {
            var shiftExpanded by remember { mutableStateOf(false) }
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
                ExposedDropdownMenuBox(
                    expanded = paramExpanded,
                    onExpandedChange = { paramExpanded = it },
                    modifier = Modifier.weight(1f)
                ) {
                    OutlinedTextField(
                        value = param,
                        onValueChange = { v ->
                            val cleanB = v.filter { c -> c.isDigit() || c == '.' }
                            onAirChange(
                                state.copy(
                                    airParam = cleanB,
                                    airRttyShift = Protocol.defaultRttyShiftForBaud(cleanB)
                                )
                            )
                        },
                        label = { Text("Бод") },
                        singleLine = true,
                        modifier = Modifier.menuAnchor().fillMaxWidth()
                    )
                    ExposedDropdownMenu(expanded = paramExpanded, onDismissRequest = { paramExpanded = false }) {
                        Protocol.RTTY_BAUD_PRESETS.forEach { b ->
                            val autoSh = Protocol.defaultRttyShiftForBaud(b)
                            DropdownMenuItem(text = { Text("$b (${autoSh} Гц)") }, onClick = {
                                onAirChange(state.copy(airParam = b, airRttyShift = autoSh))
                                paramExpanded = false
                            })
                        }
                    }
                }
                ExposedDropdownMenuBox(
                    expanded = shiftExpanded,
                    onExpandedChange = { shiftExpanded = it },
                    modifier = Modifier.width(96.dp)
                ) {
                    OutlinedTextField(
                        value = rttyShift,
                        onValueChange = { v -> onAirChange(state.copy(airRttyShift = v.filter(Char::isDigit))) },
                        label = { Text("Разнос") },
                        singleLine = true,
                        modifier = Modifier.menuAnchor().fillMaxWidth()
                    )
                    ExposedDropdownMenu(expanded = shiftExpanded, onDismissRequest = { shiftExpanded = false }) {
                        Protocol.RTTY_SHIFT_PRESETS.forEach { sh ->
                            DropdownMenuItem(text = { Text("$sh Гц") }, onClick = {
                                onAirChange(state.copy(airRttyShift = sh))
                                shiftExpanded = false
                            })
                        }
                    }
                }
                FilterChip(
                    selected = rttyInv,
                    onClick = { onAirChange(state.copy(airRttyInv = !rttyInv)) },
                    label = { Text("INV") }
                )
            }
        } else if (mode in listOf("CW", "RSID")) {
            val presets = if (mode == "CW") Protocol.CW_WPM_PRESETS else Protocol.RSID_NAMES.keys.map { it.toString() }
            ExposedDropdownMenuBox(expanded = paramExpanded, onExpandedChange = { paramExpanded = it }) {
                val rsidHint = if (mode == "RSID") (Protocol.RSID_NAMES[param.toIntOrNull()]?.let { " ($it)" } ?: "") else ""
                OutlinedTextField(
                    value = param,
                    onValueChange = { v -> onAirChange(state.copy(airParam = v.filter(Char::isDigit))) },
                    label = { Text(if (mode == "CW") "Скорость (WPM)" else "Код RSID$rsidHint") },
                    singleLine = true,
                    modifier = Modifier.menuAnchor().fillMaxWidth()
                )
                ExposedDropdownMenu(expanded = paramExpanded, onDismissRequest = { paramExpanded = false }) {
                    presets.forEach { p ->
                        val lbl = if (mode == "RSID") "$p (${Protocol.RSID_NAMES[p.toInt()] ?: ""})" else "$p WPM"
                        DropdownMenuItem(text = { Text(lbl) }, onClick = {
                            onAirChange(state.copy(airParam = p))
                            paramExpanded = false
                        })
                    }
                }
            }
        }

        OutlinedTextField(
            value = text,
            onValueChange = { v -> onAirChange(state.copy(airText = v)) },
            label = { Text("Текст посылки (поддержка кириллицы)") },
            singleLine = true,
            modifier = Modifier.fillMaxWidth()
        )

        Row(horizontalArrangement = Arrangement.spacedBy(8.dp), modifier = Modifier.fillMaxWidth()) {
            FilterChip(
                selected = canUseRsid && useRsid,
                onClick = { if (canUseRsid) onAirChange(state.copy(airUseRsid = !useRsid)) },
                enabled = canUseRsid,
                label = { Text("RSID", maxLines = 1, softWrap = false) },
                modifier = Modifier.weight(1f)
            )
            FilterChip(
                selected = state.revOn,
                onClick = onToggleRev,
                label = { Text(if (state.revOn) "REV*" else "REV", maxLines = 1, softWrap = false) },
                modifier = Modifier.weight(1f)
            )
        }

        Button(
            onClick = { launch(loop = false) },
            modifier = Modifier.fillMaxWidth().height(52.dp)
        ) {
            Text("ПЕРЕДАТЬ", fontSize = 16.sp, fontWeight = FontWeight.Bold)
        }

        HorizontalDivider()

        Card(
            modifier = Modifier.fillMaxWidth(),
            colors = CardDefaults.cardColors(containerColor = Color(0xFFF1F5F9))
        ) {
            val isTxBusy = state.lampOn || state.rawState in listOf(6, 7, 8)
            Column(
                modifier = Modifier.fillMaxWidth().padding(horizontal = 12.dp, vertical = 8.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp)
            ) {
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically
                ) {
                    OutlinedButton(
                        onClick = onSendPhoneGps,
                        contentPadding = PaddingValues(horizontal = 12.dp, vertical = 4.dp)
                    ) { Text("GPS", maxLines = 1, softWrap = false) }
                    Text(
                        text = state.gpsInfo,
                        fontSize = 13.sp,
                        fontFamily = FontFamily.Monospace,
                        fontWeight = FontWeight.Bold,
                        color = if (isTxBusy) Color(0xFFB91C1C) else Color.Unspecified,
                        maxLines = 1
                    )
                }

                HorizontalDivider(color = Color(0xFFE2E8F0))

                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically
                ) {
                    val datePart = state.rtcTime.substringBefore(" ").takeIf { it.contains("-") } ?: ""
                    val displayClock = if (isTxBusy) {
                        if (datePart.isNotEmpty()) "$datePart передача" else "передача"
                    } else {
                        state.rtcTime
                    }
                    OutlinedButton(
                        onClick = {
                            onSend(Protocol.buildSetTimeUtc())
                            onSend("TIME")
                        },
                        contentPadding = PaddingValues(horizontal = 12.dp, vertical = 4.dp)
                    ) { Text("Время", maxLines = 1, softWrap = false) }
                    Text(
                        text = displayClock,
                        fontSize = 13.sp,
                        fontFamily = FontFamily.Monospace,
                        fontWeight = FontWeight.Bold,
                        color = if (isTxBusy) Color(0xFFB91C1C) else Color.Unspecified,
                        maxLines = 1
                    )
                }
            }
        }
    }
}

private fun openOtgSettings(context: Context) {
    val candidates = listOf(
        Intent("android.settings.OTG_SETTINGS"),
        Intent("com.oplus.settings.OTG_SETTINGS"),
        Intent(Settings.ACTION_ACCESSIBILITY_SETTINGS),
        Intent(Settings.ACTION_SETTINGS)
    )
    for (intent in candidates) {
        try {
            intent.addFlags(Intent.FLAG_ACTIVITY_NEW_TASK)
            context.startActivity(intent)
            return
        } catch (_: Exception) {}
    }
}


