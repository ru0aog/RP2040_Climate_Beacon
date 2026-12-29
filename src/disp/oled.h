#pragma once  
// ============================================================================  
// src/disp/oled.h — SSD1306 128x32 по аппаратному I2C
// Строка 0 — постоянный статус (state/backend/freq) или override msg_status.  
// Строки 1..3 — скролл системных сообщений (21 символ, шрифт 5x7 + кириллица).  
// ============================================================================  
  
#include "disp_iface.h"  
  
#define OLED_W     128u  
#define OLED_H     32u  
#define OLED_ROWS  4u  
#define OLED_COLS  21u

// Получить активные пины SDA/SCL дисплея (false, если дисплей не найден)
bool oled_get_pins(uint8_t* sda, uint8_t* scl);

// Уведомить дисплей об активности пользователя (валкодер/кнопка -> 100% яркость)
void oled_notify_activity(void);

