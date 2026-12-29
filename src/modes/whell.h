#pragma once  
// ============================================================================  
// src/modes/whell.h — мода WHELL (waterfall text), контракт Mode  
// Текст рисуется на водопаде: 14 строк глифа = 14 тонов, пиксель = тон/тишина.  
// ============================================================================  
  
#include "mode_iface.h"  
  
// Таблица бэкенда мода WHELL  
const Mode* mode_whell(void);  

// Установка параметров: submode = font_id * 100000 + step_hz * 100 + pixel_ms (0 = дефолт 7x14, 50 Гц, 50 мс)
void whell_set_submode(uint32_t submode);
  
// Загрузка текста и кодирование (до start()).  
bool whell_load_message(const char* msg);


