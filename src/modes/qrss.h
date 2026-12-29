#pragma once
// ============================================================================
// src/modes/qrss.h — сверхмедленный телеграф QRSS (OOK) и DFCW (2-FSK 4 Гц)
// Параметр submode:
//   1..60    -> QRSS с длительностью точки N секунд (напр. 3 = QRSS3, 6 = QRSS6)
//   101..160 -> DFCW с длительностью точки (N - 100) секунд (напр. 103 = DFCW3)
// ============================================================================

#include "mode_iface.h"

const Mode* mode_qrss(void);
void qrss_set_submode(uint32_t submode);
bool qrss_load_message(const char* msg);

