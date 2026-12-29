#pragma once
// ============================================================================
// src/led.h — heartbeat-индикация на WS2812B и дискретный TX-индикатор (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Спецификация:
//  - Heartbeat на WS2812B (период 1000 мс: набор -> вспышка -> спад -> пауза):
//      зелёный       — режим МАЯК в ожидании (IDLE/SLEEP)
//      красный       — режим МАЯК при передаче (TX_ACTIVE)
//      циановый      — режим АПРС (KISS TNC) в ожидании
//      малиновый     — режим АПРС (KISS TNC) при передаче
//      синий         — ошибка (ERROR_RECOVERY)
//  - Динамический пересчёт таймингов bit-bang WS2812B (send_byte в RAM)
//    пропорционально текущей частоте clk_sys (76..412 МГц при PDDS-автотюне);
//  - Дискретный TX-индикатор на пине [PIN_LED] из SET.TXT (независим от
//    LED_ENABLE, поддерживает инверсию):
//      CW         — зеркало ключа (мигает в такт посылкам)
//      RTTY       — уровень MARK
//      JTTY       — вспышка на кадре
//      RSID/{CAR} — поднят на время сегмента («несущая есть»).
//
// Зависимости (для экспорта в сторонние проекты):
//   - Файлы: src/beacon_state.h,
//            (<hardware/gpio.h>, <hardware/timer.h>, <hardware/sync.h>, <hardware/clocks.h>)
//   - Аппаратура/шины: GPIO адресного светодиода WS2812B и GPIO TX-индикатора
//
// Порядок использования (API):
//   1. led_init(pin) / led_tx_init(pin, invert) — инициализация в setup() по
//      параметрам [PIN_RGB_LED] и [PIN_LED] из конфигурации;
//   2. led_poll() — регулярный вызов в loop() для отрисовки огибающей heartbeat;
//   3. led_tx(on) — управление индикатором передачи из кодеков мод;
//   4. led_set_enabled(on) / led_set(r,g,b) / led_off() — управление RGB LED.
// ============================================================================

#include <Arduino.h>  
  
void led_init(int8_t pin);                      // пин WS2812B (-1 = отключён)
void led_poll(void);                            // heartbeat, вызывать из loop()  
void led_set(uint8_t r, uint8_t g, uint8_t b);  // произвольный цвет 0..255  
void led_off(void);                             // погасить  
void led_set_enabled(bool on);                  // глушит heartbeat (SLEEP/USB)  
bool led_enabled(void);
  
// TX-индикатор на пине [PIN_LED] из SET.TXT:
//   CW   — зеркало ключа (мигает в такт посылкам)
//   RTTY — уровень MARK
//   JTTY — вспышка на кадре  
//   RSID/{CAR} — поднят на время сегмента («несущая есть»)    
// LED_ENABLE=0 глушит только RGB-heartbeat; TX-пин отключается  
// через [PIN_LED]=-1.
void led_tx_init(int8_t pin, bool invert = false); // пин на выход (-1 = off), invert=true -> LOW=вкл
void led_tx(bool on);                              // уровень TX-индикатора  

