// ============================================================================
// src/led.cpp — реализация bit-bang WS2812B heartbeat и TX-индикатора
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================
  
#include <Arduino.h>  
#include <hardware/gpio.h>  
#include <hardware/timer.h>  
#include <hardware/sync.h>  
#include "led.h"  
#include "beacon_state.h"     // rt.state, rt.is_transmitting  
#include "keyer.h"            // sysmode_aprs_mode()
  
// Как в af_led.cpp: адресные LED на GP16 (Zero) и GP23 (YD-RP2040)  
// драйвятся параллельно одной маской — прошивка работает на обеих платах.  
#define LED_PICO_PIN  25  
static int8_t   s_rgb_pin  = -1;
static uint32_t s_rgb_mask = 0;
  
static bool s_enabled = true;

// TX-индикатор: пин из [PIN_LED]; -1 (255) = отключён.  
// Независим от LED_ENABLE — глушится только своим параметром.
// Пин может совпадать с LED_PICO_PIN — тогда он работает как TX-индикатор
// (heartbeat-мигание GP25 всё равно закомментировано).
static int8_t   s_tx_pin  = -1;
static uint32_t s_tx_mask = 0;
static bool     s_tx_inv  = false;
    
void led_tx_init(int8_t pin, bool invert) {    
  if (s_tx_mask && s_tx_pin != pin && s_tx_pin >= 0) {
    sio_hw->gpio_clr = s_tx_mask;
    gpio_set_dir((uint8_t)s_tx_pin, GPIO_IN);
  }
  s_tx_pin = pin;
  s_tx_inv = invert;
  if (pin < 0 || pin >= 30) { s_tx_pin = -1; s_tx_mask = 0; return; }
  s_tx_mask = (1u << (uint8_t)pin);    
  gpio_init((uint8_t)pin);    
  gpio_set_dir((uint8_t)pin, GPIO_OUT);    
  if (s_tx_inv) sio_hw->gpio_set = s_tx_mask;
  else          sio_hw->gpio_clr = s_tx_mask;    
}    

void led_tx(bool on) {
  if (!s_tx_mask) return;
  bool lvl = s_tx_inv ? !on : on;
  if (lvl) sio_hw->gpio_set = s_tx_mask;
  else     sio_hw->gpio_clr = s_tx_mask;
}

void led_set_enabled(bool on) {      
  s_enabled = on;      
  if (!on) { led_off(); sio_hw->gpio_clr = (1u << LED_PICO_PIN); }
}
bool led_enabled(void) { return s_enabled; }

// Тайминги WS2812B bit-bang. Константы подобраны под ~133 МГц;  
// PDDS-автотюн разгоняет clk_sys до 76..412 МГц — пересчитываем  
// счётчики пропорционально реальной частоте на каждый байт.  
#include <hardware/clocks.h>   // clock_get_hz — можно в начало файла  
  
static void __time_critical_func(send_byte)(uint8_t v) {  
  // масштаб = clk_sys / 133 МГц, в Q8 для точности  
  uint32_t clk = clock_get_hz(clk_sys);  
  uint32_t k = clk / (133000000u / 256u);          // ~256 при 133 МГц  
  if (k < 64) k = 64;                              // защита от мусора  
  uint32_t d1h = (40u * k) >> 8;                   // '1': high  
  uint32_t d1l = (15u * k) >> 8;                   // '1': low  
  uint32_t d0h = (4u  * k) >> 8;                   // '0': high  
  uint32_t d0l = (80u * k) >> 8;                   // '0': low  
  if (d0h < 2) d0h = 2;                            // минимальный фронт '0'  
  for (int i = 7; i >= 0; i--) {  
    if ((v >> i) & 1) {  
      sio_hw->gpio_set = s_rgb_mask;  
      for (volatile uint32_t d = 0; d < d1h; d++);  
      sio_hw->gpio_clr = s_rgb_mask;  
      for (volatile uint32_t d = 0; d < d1l; d++);  
    } else {  
      sio_hw->gpio_set = s_rgb_mask;  
      for (volatile uint32_t d = 0; d < d0h; d++);  
      sio_hw->gpio_clr = s_rgb_mask;  
      for (volatile uint32_t d = 0; d < d0l; d++);  
    }      
  }      
} 
  
void __not_in_flash_func(led_set)(uint8_t r, uint8_t g, uint8_t b) {  
  if (!s_rgb_mask) return;
  uint32_t irq = save_and_disable_interrupts();  
  send_byte(g);   // WS2812B: порядок GRB  
  send_byte(r);  
  send_byte(b);  
  restore_interrupts(irq);  
  uint32_t t0 = timer_hw->timerawl;          // latch >=600 мкс  
  while ((uint32_t)(timer_hw->timerawl - t0) < 600u) { }  
}  
  
void __not_in_flash_func(led_off)(void) { led_set(0, 0, 0); }  
  
void led_init(int8_t pin) {        
  if (s_rgb_mask && s_rgb_pin != pin && s_rgb_pin >= 0) {
    sio_hw->gpio_clr = s_rgb_mask;
    gpio_set_dir((uint8_t)s_rgb_pin, GPIO_IN);
  }
  s_rgb_pin = pin;
  if (pin >= 0 && pin < 30) {
    s_rgb_mask = (1u << (uint8_t)pin);
    gpio_init((uint8_t)pin);
    gpio_set_dir((uint8_t)pin, GPIO_OUT);
    sio_hw->gpio_clr = s_rgb_mask;
    if (s_enabled) led_set(0, 0, 10);
  } else {
    s_rgb_pin = -1;
    s_rgb_mask = 0;
  }
}
  
// ----------------------------------------------------------------------------  
// Heartbeat: огибающая 0..50 по фазе 1 с; цвет — по состоянию маяка.  
// ----------------------------------------------------------------------------  
void led_poll(void) {
  if (!s_enabled || !s_rgb_mask) return;
  
  static uint32_t t0 = 0;  
  static uint8_t last_r = 0xFF, last_g = 0xFF, last_b = 0xFF;  
  
  uint32_t ph = (millis() - t0) % 1000;  
  uint8_t e;   // огибающая яркости  
  
  if (ph < 200)       e = (uint8_t)((ph * 7) / 200);          // набор ~3%  
  else if (ph < 220)  e = 50;                                 // вспышка 20 мс  
  else if (ph < 500)  e = (uint8_t)(50 - ((ph - 220) * 50) / 280); // спад  
  else                e = 0;                                  // тишина  


  uint8_t r, g, b;  
  SysOpMode sm = sysmode_get();
  if (rt.state == ST_TX_ACTIVE || rt.is_transmitting) {  
    if      (sm == SYS_MODE_APRS) { r = e; g = 0; b = e; }         // АПРС TX — малиновый
    else if (sm == SYS_MODE_CW)   { r = e / 2; g = e / 2; b = 0; } // ТЛГ TX — спокойный тёплый жёлто-зелёный
    else                          { r = e; g = 0; b = 0; }         // МАЯК TX — красный
  } else if (rt.state == ST_ERROR_RECOVERY) {  
    r = 0; g = 0; b = e;                                           // ошибка — синий  
  } else if (sm == SYS_MODE_APRS) {  
    r = 0; g = e; b = e;                                           // АПРС ожидание — циановый
  } else if (sm == SYS_MODE_CW) {  
    r = e / 3; g = e / 2; b = 0;                                   // ТЛГ ожидание — мягкий салатовый
  } else {  
    r = 0; g = e; b = 0;                                           // МАЯК ожидание — зелёный  
  }  

/*
  uint8_t r, g, b;  
  if (rt.state == ST_TX_ACTIVE || rt.is_transmitting) {  
    r = 10; g = 0; b = 0;             // TX — постоянный слабый красный (без мигания)  
  } else if (rt.state == ST_ERROR_RECOVERY) { 
    r = 0; g = 0; b = e;              // ошибка — синий  
  } else {  
    r = 0; g = e; b = 0;              // норма — зелёный  
  }  
*/

  if (r != last_r || g != last_g || b != last_b) {    
    led_set(r, g, b);    
    last_r = r; last_g = g; last_b = b;    
  }    
  

  // LED-светодиод отключил т.к. мигание давало помеху на излучаемый сигнал, 
  // возможно при разгоне до 400 МГц не хватает энергии питания.
  // С RGB-светодиодом такой проблемы нет
  /*
  // GP25: мигает в такт огибающей — живой loop() виден и на обычной Pico
  static bool last_on = false;
  bool on = (e > 0);
  if (on != last_on) {
    if (on) sio_hw->gpio_set = (1u << LED_PICO_PIN);
    else    sio_hw->gpio_clr = (1u << LED_PICO_PIN);
    last_on = on;
  }
  */

  //sio_hw->gpio_set = (1u << LED_PICO_PIN);

}

