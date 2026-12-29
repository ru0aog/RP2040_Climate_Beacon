#pragma once
// ============================================================================
// src/modes/mfsk_engine.h — общий MFSK-движок для THOR/MFSK16/DominoEX/FSQ/
// Olivia/Contestia. Сетка тонов, переключение через vfo_tone(), RSID-кодирование.
// ============================================================================

#include <Arduino.h>
#include "mode_iface.h"

// Подготовка сетки: base_mHz — тон 0, step_mHz — шаг, ntones — число тонов.
// Вызывает vfo_prepare_grid(base_mHz, step_mHz, ntones, false).
bool mfsk_prepare(uint64_t base_mHz, uint64_t step_mHz, uint8_t ntones);

// Переключение тона через vfo_tone().
bool mfsk_set_tone(uint8_t tone);

// RSID-кодирование (15 символов GF(16)) — только массив, без передачи.
void rsid_encode(uint16_t code, uint8_t* rsid /*15*/);

// Таблицы varicode (общие для THOR/MFSK16/DominoEX/FSQ).
extern const char* const mfsk_varicode[256];
extern const char* const thor_varicode[91];
// extern const uint8_t domino_varicode[512][3];
// extern const uint8_t fsq_varicode[256][2];

