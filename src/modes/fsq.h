#pragma once
// ============================================================================
// src/modes/fsq.h — мода FSQ-4.5 (33 тона, 8.789 Гц, 256 мс, fsq_varicode,
// IFK+ +1, кадр " \n<CALL>:текст\n ", RSID 114). Неблокирующий Mode-контракт.
// Порт из thor_modem.cpp (RP2040_beacon).
// ============================================================================

#include "mode_iface.h"

const Mode* mode_fsq(void);

// Выбор скорости FSQ: 15 (1.5), 20 (2.0), 30 (3.0), 45 (4.5, дефолт), 60 (6.0)
void fsq_set_submode(uint32_t submode);

// Загрузка текста и кодирование (до start()).
bool fsq_load_message(const char* msg);

