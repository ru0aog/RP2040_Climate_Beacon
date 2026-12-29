#pragma once
// ============================================================================
// src/modes/ft8.h — мода FT8 (8-FSK, 6.25 Гц, 0.160 с/симв, 79 символов)
// Поддерживает стандартные маяковые сообщения ("CQ <CALL> <GRID4>")
// и произвольный свободный текст до 13 символов (i3=0, n3=0).
// ============================================================================

#include "mode_iface.h"

const Mode* mode_ft8(void);
bool ft8_load_message(const char* msg, bool wait_slot = false);

void ft8_set_submode(uint32_t submode); // 8 = FT8 (дефолт), 4 = FT4 (4-FSK 48мс), 10 = JS8 (FreeText)

