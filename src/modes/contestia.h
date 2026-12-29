#pragma once
// ============================================================================
// src/modes/contestia.h — мода Contestia 8/250 (Walsh 32, scramble 0xEDB88320)
// ============================================================================

#include "mode_iface.h"

const Mode* mode_contestia(void);

// Выбор подмоды Contestia: tones*10000 + bw (напр. 40125, 40250, 80250, 80500, 160500, 161000, 321000)
void contestia_set_submode(uint32_t submode);

bool contestia_load_message(const char* msg);

