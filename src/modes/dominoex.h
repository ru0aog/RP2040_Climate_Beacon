#pragma once
// ============================================================================
// src/modes/dominoex.h — мода DominoEX 8 (18 тонов, 15.625 Гц, 128 мс,
// nibble-varicode, IFK+ +2, RSID 86). Неблокирующий Mode-контракт.
// Порт из thor_modem.cpp (RP2040_beacon).
// ============================================================================

#include "mode_iface.h"

const Mode* mode_dominoex(void);

// Выбор подмоды DominoEX: 4, 5, 8 (дефолт), 11, 16, 22
void dominoex_set_submode(uint32_t submode);

// Загрузка текста и кодирование в последовательность тонов (до start()).
bool dominoex_load_message(const char* msg);

