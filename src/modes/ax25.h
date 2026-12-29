#pragma once
// ============================================================================
// src/modes/ax25.h — мода AX.25 (APRS-совместимый UI-кадр, AFSK Bell 202)
// Порт ax25_modem.cpp из RP2040_beacon под неблокирующий контракт Mode.
// ============================================================================

#include "mode_iface.h"

// Таблица бэкенда мода AX.25
const Mode* mode_ax25(void);

// Загрузка payload UI-кадра. Адреса dest/src берутся из hw_cfg
// (AX25_DEST_CALL, AX25_DEST_SSID) и tx_cfg.callsign.
// Возвращает false, если payload пуст или не влез в AX25_MAX_PAYLOAD.
bool ax25_load_message(const char* payload);

// Загрузка готового сырого кадра AX.25 (без флагов 0x7E и без FCS), принятого по KISS TNC.
// Добавляет преамбулу 0x7E, bit-stuffing, контрольную сумму FCS и завершающие флаги.
bool ax25_load_raw_frame(const uint8_t* frame, uint16_t len);

// Подрежимы AX.25:
//   300, 600, 1200, 2400             -> классический AFSK + NRZI
//   94800, 99600, 919200             -> спутниковый FSK G3RUH (4800 / 9600 / 19200 бод, скремблер X^17+X^12+1)
//   81200, 82400, 83600, 84800, 87200 -> Manchester FSK (1200 / 2400 / 3600 / 4800 / 7200 бод)
void ax25_set_submode(uint32_t submode);

// Подготовка двухтональной сетки Bell 202 вокруг центральной частоты.
// mark = freq - 100 Гц, space = freq + 100 Гц (разнос 200 Гц, 300 бод).
// Вызывается из st_tx_prepare перед vfo_prepare_grid.
void ax25_prepare_frequencies(uint32_t center_hz, bool invert);

