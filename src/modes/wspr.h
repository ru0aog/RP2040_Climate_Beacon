#pragma once
// ============================================================================
// src/modes/wspr.h — мода WSPR-2 (4-FSK, 1.4648 Гц, 0.6827 с/симв, 162 символа)
// ============================================================================

#include "mode_iface.h"

const Mode* mode_wspr(void);

// Загрузка параметров WSPR (до start()):
//   callsign  — позывной (напр. "RU0AOG", до 6 символов стандартного формата WSPR)
//   grid4     — 4-значный QTH-локатор (напр. "NO66")
//   power_dbm — мощность в дБм (0..60, по умолчанию 20)
//   wait_even — true: дождаться начала ближайшей чётной минуты UTC (для расписания)
bool wspr_load_message(const char* callsign, const char* grid4, uint8_t power_dbm, bool wait_even = false);

