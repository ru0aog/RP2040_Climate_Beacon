package ru0aog.beaconpanel.ui

import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import ru0aog.beaconpanel.proto.Protocol

@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun ScheduleTab(
    schedLines: List<String>,
    txData: Protocol.TxFileData,
    onTxDataChange: (Protocol.TxFileData) -> Unit,
    onRefreshSched: () -> Unit,
    onReadTx: () -> Unit,
    onWriteTx: (Protocol.TxFileData) -> Unit
) {
    var subTab by remember { mutableIntStateOf(0) } // 0 = Окно SCHED, 1 = Редактор TX.TXT
    var editingIndex by remember { mutableStateOf<Int?>(null) }

    Column(modifier = Modifier.fillMaxSize()) {
        TabRow(selectedTabIndex = subTab) {
            Tab(selected = subTab == 0, onClick = { subTab = 0 }, text = { Text("Окно SCHED") })
            Tab(selected = subTab == 1, onClick = { subTab = 1 }, text = { Text("Редактор TX.TXT") })
        }

        if (subTab == 0) {
            Column(
                modifier = Modifier
                    .fillMaxSize()
                    .verticalScroll(rememberScrollState())
                    .padding(10.dp),
                verticalArrangement = Arrangement.spacedBy(8.dp)
            ) {
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                    verticalAlignment = Alignment.CenterVertically
                ) {
                    Text(
                        "Расписание (SCHED)",
                        fontWeight = FontWeight.Bold,
                        fontSize = 15.sp,
                        modifier = Modifier.weight(1f)
                    )
                    Button(
                        onClick = onRefreshSched,
                        contentPadding = PaddingValues(horizontal = 14.dp, vertical = 6.dp)
                    ) {
                        Text("Обновить", maxLines = 1, softWrap = false)
                    }
                }

                val text = if (schedLines.isEmpty()) {
                    "Нажмите «Обновить» для запроса таблицы расписания с маяка"
                } else {
                    schedLines.joinToString("\n")
                }

                Box(
                    modifier = Modifier
                        .fillMaxWidth()
                        .horizontalScroll(rememberScrollState())
                        .background(Color(0xFFF3F4F6))
                        .padding(8.dp)
                ) {
                    Text(
                        text = text,
                        fontSize = 9.5.sp,
                        fontFamily = FontFamily.Monospace,
                        lineHeight = 13.sp,
                        softWrap = false
                    )
                }
            }
        } else {
            Column(
                modifier = Modifier
                    .fillMaxSize()
                    .verticalScroll(rememberScrollState())
                    .padding(10.dp),
                verticalArrangement = Arrangement.spacedBy(8.dp)
            ) {
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp), modifier = Modifier.fillMaxWidth()) {
                    OutlinedButton(onClick = onReadTx, modifier = Modifier.weight(1f)) {
                        Text("Прочитать TX.TXT")
                    }
                    Button(onClick = { onWriteTx(txData) }, modifier = Modifier.weight(1f)) {
                        Text("Записать на маяк")
                    }
                }

                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    OutlinedTextField(
                        value = txData.call,
                        onValueChange = { onTxDataChange(txData.copy(call = it)) },
                        label = { Text("Позывной [CALL]") },
                        singleLine = true,
                        modifier = Modifier.weight(1.3f)
                    )
                    OutlinedTextField(
                        value = txData.qth,
                        onValueChange = { onTxDataChange(txData.copy(qth = it)) },
                        label = { Text("QTH [QTH]") },
                        singleLine = true,
                        modifier = Modifier.weight(1f)
                    )
                }

                OutlinedTextField(
                    value = txData.msg,
                    onValueChange = { onTxDataChange(txData.copy(msg = it)) },
                    label = { Text("Общий шаблон [MSG]") },
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth()
                )

                Row(
                    modifier = Modifier.fillMaxWidth().horizontalScroll(rememberScrollState()),
                    horizontalArrangement = Arrangement.spacedBy(4.dp)
                ) {
                    Protocol.MACROS.forEach { m ->
                        AssistChip(
                            onClick = { onTxDataChange(txData.copy(msg = txData.msg + m)) },
                            label = { Text(m, fontSize = 11.sp) }
                        )
                    }
                }

                Row(horizontalArrangement = Arrangement.spacedBy(8.dp), modifier = Modifier.fillMaxWidth()) {
                    OutlinedButton(
                        onClick = {
                            if (txData.tasks.size < 32) {
                                val nextList = txData.tasks + Protocol.TaskItem()
                                onTxDataChange(txData.copy(tasks = nextList))
                                editingIndex = nextList.lastIndex
                            }
                        },
                        modifier = Modifier.weight(1f)
                    ) { Text("+ Задача") }

                    OutlinedButton(
                        onClick = {
                            if (txData.tasks.isNotEmpty() && txData.tasks.size < 32) {
                                val nextList = txData.tasks + Protocol.TaskItem(
                                    isNext = true, days = "NEXT", interval = "S5", mode = "THOR", param = "11"
                                )
                                onTxDataChange(txData.copy(tasks = nextList))
                                editingIndex = nextList.lastIndex
                            }
                        },
                        modifier = Modifier.weight(1f)
                    ) { Text("+ Шаг NEXT") }
                }

                txData.tasks.forEachIndexed { idx, task ->
                    Card(
                        modifier = Modifier
                            .fillMaxWidth()
                            .clickable { editingIndex = idx },
                        colors = CardDefaults.cardColors(
                            containerColor = if (task.active) Color(0xFFF8FAFC) else Color(0xFFEEEEEE)
                        )
                    ) {
                        Row(
                            modifier = Modifier.padding(10.dp),
                            verticalAlignment = Alignment.CenterVertically,
                            horizontalArrangement = Arrangement.spacedBy(8.dp)
                        ) {
                            Column(Modifier.weight(1f)) {
                                val trig = if (task.isNext && idx > 0) "↳ NEXT (${task.interval})" else "${task.days} ${task.start}-${task.end} (${task.interval})"
                                Text(
                                    "#${idx.toString().padStart(2, '0')}  ${task.mode}  •  ${task.freq} Гц",
                                    fontWeight = FontWeight.Bold,
                                    fontSize = 13.sp
                                )
                                Text(trig, fontSize = 12.sp, color = Color.DarkGray)
                                if (task.msg.isNotBlank()) {
                                    Text("| ${task.msg}", fontSize = 11.sp, color = Color(0xFF1E40AF), maxLines = 1)
                                }
                            }
                            Switch(
                                checked = task.active,
                                onCheckedChange = { chk ->
                                    val upd = txData.tasks.toMutableList()
                                    upd[idx] = task.copy(active = chk)
                                    onTxDataChange(txData.copy(tasks = upd))
                                }
                            )
                        }
                    }
                }
            }
        }
    }

    val editIdx = editingIndex
    if (editIdx != null && editIdx in txData.tasks.indices) {
        TaskEditDialog(
            index = editIdx,
            task = txData.tasks[editIdx],
            onDismiss = { editingIndex = null },
            onSave = { updated ->
                val list = txData.tasks.toMutableList()
                list[editIdx] = updated
                onTxDataChange(txData.copy(tasks = list))
                editingIndex = null
            },
            onDelete = {
                val list = txData.tasks.toMutableList()
                list.removeAt(editIdx)
                if (list.isNotEmpty() && list[0].isNext) {
                    list[0] = list[0].copy(isNext = false, days = "DAILY")
                }
                onTxDataChange(txData.copy(tasks = list))
                editingIndex = null
            }
        )
    }
}

@OptIn(ExperimentalMaterial3Api::class)
@Composable
private fun TaskEditDialog(
    index: Int,
    task: Protocol.TaskItem,
    onDismiss: () -> Unit,
    onSave: (Protocol.TaskItem) -> Unit,
    onDelete: () -> Unit
) {
    var mode by remember { mutableStateOf(task.mode) }
    var isNext by remember { mutableStateOf(task.isNext && index > 0) }
    var days by remember { mutableStateOf(task.days) }
    var start by remember { mutableStateOf(task.start) }
    var end by remember { mutableStateOf(task.end) }
    var interval by remember { mutableStateOf(task.interval) }
    var freq by remember { mutableStateOf(task.freq) }
    var param by remember { mutableStateOf(task.param) }
    var baud by remember { mutableStateOf(task.baud) }
    var shift by remember { mutableStateOf(task.shift) }
    var msg by remember { mutableStateOf(task.msg) }
    var modeExp by remember { mutableStateOf(false) }

    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text("Задача #${index.toString().padStart(2, '0')}") },
        text = {
            Column(
                modifier = Modifier.verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(6.dp)
            ) {
                ExposedDropdownMenuBox(expanded = modeExp, onExpandedChange = { modeExp = it }) {
                    OutlinedTextField(
                        value = mode, onValueChange = {}, readOnly = true,
                        label = { Text("Мода") }, singleLine = true,
                        modifier = Modifier.menuAnchor().fillMaxWidth()
                    )
                    ExposedDropdownMenu(expanded = modeExp, onDismissRequest = { modeExp = false }) {
                        Protocol.SCHED_MODES.forEach { m ->
                            DropdownMenuItem(text = { Text(m) }, onClick = {
                                mode = m
                                if (m == "RTTY") param = "0"
                                modeExp = false
                            })
                        }
                    }
                }

                if (index > 0) {
                    Row(verticalAlignment = Alignment.CenterVertically) {
                        Checkbox(checked = isNext, onCheckedChange = {
                            isNext = it
                            if (it && !interval.uppercase().startsWith("S")) interval = "S5"
                        })
                        Text("Следом за предыдущей (NEXT)")
                    }
                }

                OutlinedTextField(
                    value = freq,
                    onValueChange = { freq = it.filter(Char::isDigit) },
                    label = { Text("Частота, Гц") },
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth()
                )

                if (!isNext) {
                    OutlinedTextField(
                        value = days,
                        onValueChange = { days = it },
                        label = { Text("Дни (DAILY, WD, WE, 1..7)") },
                        singleLine = true,
                        modifier = Modifier.fillMaxWidth()
                    )
                    Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                        OutlinedTextField(
                            value = start, onValueChange = { start = it },
                            label = { Text("Старт UTC") }, singleLine = true, modifier = Modifier.weight(1f)
                        )
                        OutlinedTextField(
                            value = end, onValueChange = { end = it },
                            label = { Text("Стоп UTC") }, singleLine = true, modifier = Modifier.weight(1f)
                        )
                    }
                }

                OutlinedTextField(
                    value = interval,
                    onValueChange = { interval = it },
                    label = { Text(if (isNext) "Пауза после пред. (Sсек)" else "Интервал (мин или Sсек)") },
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth()
                )

                if (mode == "RTTY") {
                    Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                        OutlinedTextField(
                            value = baud, onValueChange = { baud = it },
                            label = { Text("Бод (45.45)") }, singleLine = true, modifier = Modifier.weight(1f)
                        )
                        OutlinedTextField(
                            value = shift, onValueChange = { shift = it },
                            label = { Text("Разнос (±170)") }, singleLine = true, modifier = Modifier.weight(1f)
                        )
                    }
                } else {
                    OutlinedTextField(
                        value = param,
                        onValueChange = { param = it.filter(Char::isDigit) },
                        label = { Text("Параметр / Подрежим / WPM") },
                        singleLine = true,
                        modifier = Modifier.fillMaxWidth()
                    )
                }

                OutlinedTextField(
                    value = msg,
                    onValueChange = { msg = it },
                    label = { Text("Свой текст | (пусто = [MSG])") },
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth()
                )
            }
        },
        confirmButton = {
            Button(onClick = {
                onSave(
                    task.copy(
                        mode = mode,
                        isNext = isNext,
                        days = if (isNext) "NEXT" else days.ifEmpty { "DAILY" },
                        start = start.ifEmpty { "00:00" },
                        end = end.ifEmpty { "23:59" },
                        interval = interval.ifEmpty { if (isNext) "S5" else "S60" },
                        freq = freq.ifEmpty { "14065000" },
                        param = if (mode == "RTTY") "0" else param.ifEmpty { "0" },
                        baud = baud.ifEmpty { "45.45" },
                        shift = shift.ifEmpty { "170" },
                        msg = msg
                    )
                )
            }) { Text("Сохранить") }
        },
        dismissButton = {
            Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                TextButton(onClick = onDelete) { Text("Удалить", color = Color.Red) }
                TextButton(onClick = onDismiss) { Text("Отмена") }
            }
        }
    )
}

@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun SettingsTab(
    setData: Protocol.SetFileData,
    onSetDataChange: (Protocol.SetFileData) -> Unit,
    onReadSet: () -> Unit,
    onWriteSet: (Protocol.SetFileData) -> Unit
) {
    val conflicts = remember(setData) { Protocol.findPinConflicts(setData) }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .verticalScroll(rememberScrollState())
            .padding(10.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp)
    ) {
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp), modifier = Modifier.fillMaxWidth()) {
            OutlinedButton(onClick = onReadSet, modifier = Modifier.weight(1f)) {
                Text("Прочитать SET.TXT")
            }
            Button(onClick = { onWriteSet(setData) }, modifier = Modifier.weight(1f)) {
                Text("Записать на маяк")
            }
        }

        if (conflicts.isNotEmpty()) {
            Card(colors = CardDefaults.cardColors(containerColor = Color(0xFFFEE2E2))) {
                Text(
                    text = "⚠ КОНФЛИКТ ПИНОВ: " + conflicts.joinToString("; "),
                    color = Color(0xFFB91C1C),
                    fontWeight = FontWeight.Bold,
                    fontSize = 12.sp,
                    modifier = Modifier.padding(8.dp)
                )
            }
        } else {
            Text(
                "✔ Конфликтов GPIO не обнаружено",
                color = Color(0xFF15803D),
                fontSize = 12.sp,
                fontWeight = FontWeight.SemiBold
            )
        }

        if (setData.sysUsed.isNotEmpty()) {
            Card(colors = CardDefaults.cardColors(containerColor = Color(0xFFF1F5F9))) {
                Column(Modifier.padding(8.dp)) {
                    Text("Занятые пины периферией (просмотр):", fontWeight = FontWeight.Bold, fontSize = 12.sp)
                    setData.sysUsed.forEach { (gpio, devs) ->
                        Text("GPIO $gpio → $devs", fontSize = 11.sp, fontFamily = FontFamily.Monospace)
                    }
                }
            }
        }

        Protocol.SET_GROUPS.forEach { (grpTitle, items) ->
            var expanded by remember { mutableStateOf(false) }
            Card(modifier = Modifier.fillMaxWidth()) {
                Column(Modifier.padding(8.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    Row(
                        modifier = Modifier
                            .fillMaxWidth()
                            .clickable { expanded = !expanded }
                            .padding(vertical = 4.dp),
                        horizontalArrangement = Arrangement.SpaceBetween,
                        verticalAlignment = Alignment.CenterVertically
                    ) {
                        Text(grpTitle, fontWeight = FontWeight.Bold, fontSize = 14.sp)
                        Text(if (expanded) "▲" else "▼", fontSize = 13.sp)
                    }

                    if (expanded) {
                        items.forEach { def ->
                            val curVal = setData.values[def.tag] ?: def.defaultVal
                            Row(
                                modifier = Modifier.fillMaxWidth(),
                                verticalAlignment = Alignment.CenterVertically,
                                horizontalArrangement = Arrangement.spacedBy(8.dp)
                            ) {
                                Column(Modifier.weight(1f)) {
                                    Text("[${def.tag}]", fontWeight = FontWeight.Bold, fontSize = 12.sp, fontFamily = FontFamily.Monospace)
                                    Text(def.title, fontSize = 11.sp, color = Color.DarkGray)
                                }
                                if (def.choices != null) {
                                    var dd by remember { mutableStateOf(false) }
                                    ExposedDropdownMenuBox(
                                        expanded = dd,
                                        onExpandedChange = { dd = it },
                                        modifier = Modifier.width(96.dp)
                                    ) {
                                        OutlinedTextField(
                                            value = curVal, onValueChange = {}, readOnly = true,
                                            singleLine = true, modifier = Modifier.menuAnchor().fillMaxWidth()
                                        )
                                        ExposedDropdownMenu(expanded = dd, onDismissRequest = { dd = false }) {
                                            def.choices.forEach { ch ->
                                                DropdownMenuItem(text = { Text(ch) }, onClick = {
                                                    val upd = setData.values.toMutableMap()
                                                    upd[def.tag] = ch
                                                    onSetDataChange(setData.copy(values = upd))
                                                    dd = false
                                                })
                                            }
                                        }
                                    }
                                } else {
                                    OutlinedTextField(
                                        value = curVal,
                                        onValueChange = { nv ->
                                            val upd = setData.values.toMutableMap()
                                            upd[def.tag] = nv
                                            onSetDataChange(setData.copy(values = upd))
                                        },
                                        singleLine = true,
                                        modifier = Modifier.width(115.dp)
                                    )
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

