#pragma once
// ============================================================================
// src/modes/navtex.h — морской протокол NAVTEX / SITOR-B (CCIR 476, 100 бод, 170 Гц)
// ============================================================================

#include "mode_iface.h"

const Mode* mode_navtex(void);
bool navtex_load_message(const char* msg);

