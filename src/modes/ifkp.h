#pragma once
// ============================================================================
// src/modes/ifkp.h — мода IFKP (33 тона, 11.697 Гц, 500 мс, инкрементальный
// сдвиг (current_tone + delta) % 33, транслитерация кириллицы, RSID 1171).
// Неблокирующий Mode-контракт. Порт из ifkp_modem.cpp (RP2040_beacon).
// ============================================================================

#include "mode_iface.h"

const Mode* mode_ifkp(void);

// Выбор скорости IFKP: 5 (0.5), 10 (1.0, дефолт), 20 (2.0)
void ifkp_set_submode(uint32_t submode);

// Загрузка текста и кодирование (до start()).
bool ifkp_load_message(const char* msg);

