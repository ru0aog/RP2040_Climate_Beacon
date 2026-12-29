#pragma once
// ============================================================================
// src/modes/mfsk_engine.h — общие примитивы кодирования MFSK и RSID (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Спецификация:
//  - Общие функции подготовки сетки частот и переключения тонов через VFO;
//  - Кодировщик 15-символьного маркера RSID в поле Галуа GF(16);
//  - Эталонные таблицы Varicode для семейств MFSK16, THOR, DominoEX и FSQ.
//
// Зависимости:
//   - Файлы: src/modes/mode_iface.h, src/vfo/vfo.h, src/diagnostics.h,
//            src/beacon_state.h (<Arduino.h>)
//   - Аппаратура/шины: косвенно через менеджер VFO
//
// Порядок использования (API):
//   1. Подключается в реализации кодеков MFSK16, THOR, DominoEX, FSQ, Olivia
//      и Contestia.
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

