// ============================================================================  
// src/disp/lcd.cpp — HD44780 через PCF8574 (0x27/0x3F), 2x16 / 4x20.  
// ЗАГЛУШКА: драйвер появится с железом. Реализовать по DispEngine:  
//   init  — PCF8574 expander write, HD44780 init-seq (4-bit mode)  
//   putc  — скролл строк 1..rows-1 (строка 0 — статус, как у OLED)  
//   poll  — dirty-on-change, пересборка статуса из rt  
// ============================================================================  
  
#include "disp_iface.h"  
  
const DispEngine* disp_engine_lcd(void) {  
  return nullptr;   // TODO: HD44780+PCF8574 — реализовать при появлении железа  
}
