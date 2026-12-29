#pragma once
// ============================================================================
// src/modes/mfsk16.h — семейство мод MFSK (MFSK-4 / 8 / 11 / 16 / 22 / 31 /
// 32 / 64 / 128), FEC K=7, перемежитель symbits×depth, Gray.
// ============================================================================

#include <stdint.h>
#include "mode_iface.h"

const Mode* mode_mfsk16(void);

// Выбор подрежима по коду: 4, 8, 11, 16 (дефолт), 22, 31, 32, 64, 128
void mfsk16_set_submode(uint32_t submode);

bool mfsk16_load_message(const char* msg);

