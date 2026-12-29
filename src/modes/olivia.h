#pragma once
// ============================================================================
// src/modes/olivia.h — мода Olivia 8/250 (Walsh 64, scramble, 8 тонов)
// ============================================================================

#include "mode_iface.h"

const Mode* mode_olivia(void);

// Выбор подмоды Olivia: tones*10000 + bw (напр. 40125, 40250, 80250, 80500, 160500, 161000, 321000)
void olivia_set_submode(uint32_t submode);

// Загрузка текста и кодирование в последовательность тонов (до start()).
bool olivia_load_message(const char* msg);

