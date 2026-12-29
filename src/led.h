#pragma once  
// ============================================================================  
// src/led.h — heartbeat-индикация на WS2812B (GP16, RP2040-Zero)  
// Heartbeat (период 1000 мс): набор -> вспышка -> спад -> пауза.  
//   зелёный         — режим МАЯК в ожидании (IDLE/SLEEP)  
//   красный         — режим МАЯК при передаче (TX_ACTIVE)  
//   салатовый       — режим ТЛГ (CW) в ожидании
//   жёлто-зелёный   — режим ТЛГ (CW) при передаче
//   циановый        — режим АПРС (KISS TNC) в ожидании
//   малиновый       — режим АПРС (KISS TNC) при передаче
//   синий           — ошибка (ERROR_RECOVERY)  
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

