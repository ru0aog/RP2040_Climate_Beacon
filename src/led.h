#pragma once  
// ============================================================================  
// led.h — heartbeat-индикация на WS2812B (GP16, RP2040-Zero)  
// Порт af_led.cpp из RP2040_audio_dsp (bit-bang по SIO).  
// Heartbeat (период 1000 мс): набор -> вспышка -> спад -> пауза.  
//   зелёный  — норма (IDLE/SLEEP)  
//   красный  — передача (TX_ACTIVE)  
//   синий    — ошибка (ERROR_RECOVERY)  
// ============================================================================  
  
#include <Arduino.h>  
  
void led_init(void);                            // пин на выход, погашен  
void led_poll(void);                            // heartbeat, вызывать из loop()  
void led_set(uint8_t r, uint8_t g, uint8_t b);  // произвольный цвет 0..255  
void led_off(void);                             // погасить  
void led_set_enabled(bool on);                  // глушит heartbeat (SLEEP/USB)  
bool led_enabled(void);  