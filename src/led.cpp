// ============================================================================  
// led.cpp — heartbeat на WS2812B (GP16). Порт af_led.cpp из RP2040_audio_dsp.  
// ============================================================================  
  
#include <Arduino.h>  
#include <hardware/gpio.h>  
#include <hardware/timer.h>  
#include <hardware/sync.h>  
#include "led.h"  
#include "beacon_state.h"     // rt.state, rt.is_transmitting  
  
// Как в af_led.cpp: адресные LED на GP16 (Zero) и GP23 (YD-RP2040)  
// драйвятся параллельно одной маской — прошивка работает на обеих платах.  
#define LED_ZERO_PIN  16  
#define LED_YD_PIN    23  
#define LED_PICO_PIN  25  
static const uint32_t RGB_PINS_MASK = (1u << LED_ZERO_PIN) | (1u << LED_YD_PIN);  
static const uint32_t ALL_PINS_MASK = RGB_PINS_MASK | (1u << LED_PICO_PIN);   
  
static bool s_enabled = true;  
  
void led_set_enabled(bool on) {    
  s_enabled = on;    
  if (!on) { led_off(); sio_hw->gpio_clr = (1u << LED_PICO_PIN); }    
}    
bool led_enabled(void) { return s_enabled; }  
  
// Тайминги WS2812B bit-bang (под ~133 МГц; при разгоне clk_sys пересчитать)  
static void __time_critical_func(send_byte)(uint8_t v) {    
  for (int i = 7; i >= 0; i--) {    
    if ((v >> i) & 1) {    
      sio_hw->gpio_set = RGB_PINS_MASK;   // GP16 + GP23 параллельно    
      for (volatile int d = 0; d < 40; d++);    
      sio_hw->gpio_clr = RGB_PINS_MASK;    
      for (volatile int d = 0; d < 15; d++);    
    } else {    
      sio_hw->gpio_set = RGB_PINS_MASK;    
      for (volatile int d = 0; d < 4; d++);    
      sio_hw->gpio_clr = RGB_PINS_MASK;    
      for (volatile int d = 0; d < 80; d++);    
    }    
  }    
}    
  
void __not_in_flash_func(led_set)(uint8_t r, uint8_t g, uint8_t b) {  
  uint32_t irq = save_and_disable_interrupts();  
  send_byte(g);   // WS2812B: порядок GRB  
  send_byte(r);  
  send_byte(b);  
  restore_interrupts(irq);  
  uint32_t t0 = timer_hw->timerawl;          // latch >=600 мкс  
  while ((uint32_t)(timer_hw->timerawl - t0) < 600u) { }  
}  
  
void __not_in_flash_func(led_off)(void) { led_set(0, 0, 0); }  
  
void led_init(void) {      
  gpio_init(LED_ZERO_PIN); gpio_set_dir(LED_ZERO_PIN, GPIO_OUT);    
  gpio_init(LED_YD_PIN);   gpio_set_dir(LED_YD_PIN,   GPIO_OUT);    
  gpio_init(LED_PICO_PIN); gpio_set_dir(LED_PICO_PIN, GPIO_OUT);    
  sio_hw->gpio_clr = ALL_PINS_MASK;    
  led_set(0, 0, 10);   // слабый синий — маркер старта (GP16 и GP23)    
}      
  
// ----------------------------------------------------------------------------  
// Heartbeat: огибающая 0..50 по фазе 1 с; цвет — по состоянию маяка.  
// ----------------------------------------------------------------------------  
void led_poll(void) {  
  if (!s_enabled) return;  
  
  static uint32_t t0 = 0;  
  static uint8_t last_r = 0xFF, last_g = 0xFF, last_b = 0xFF;  
  
  uint32_t ph = (millis() - t0) % 1000;  
  uint8_t e;   // огибающая яркости  
  
  if (ph < 200)       e = (uint8_t)((ph * 7) / 200);          // набор ~3%  
  else if (ph < 220)  e = 50;                                 // вспышка 20 мс  
  else if (ph < 500)  e = (uint8_t)(50 - ((ph - 220) * 50) / 280); // спад  
  else                e = 0;                                  // тишина  


  uint8_t r, g, b;  
  if (rt.state == ST_TX_ACTIVE || rt.is_transmitting) {  
    r = e; g = 0; b = 0;              // TX — красный  
  } else if (rt.state == ST_ERROR_RECOVERY) {  
    r = 0; g = 0; b = e;              // ошибка — синий  
  } else {  
    r = 0; g = e; b = 0;              // норма — зелёный  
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