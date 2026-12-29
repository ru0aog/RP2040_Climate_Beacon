#pragma once  
// ============================================================================  
// src/modes/rtty.h — мода RTTY 45.45/170 (ITA-2), контракт Mode  
// ============================================================================  
  
#include "mode_iface.h"  
  
// Таблица бэкенда мода RTTY  
const Mode* mode_rtty(void);  
  
// Загрузка текста и кодирование в тоны (до start()).    
// invert=false: mark=+85 Гц (тон 1), space=-85 Гц (тон 0) — нормальный порядок.    
// invert=true:  mark/space меняются местами.    
// Возвращает false, если сообщение не влезло/не закодировалось.    
bool rtty_load_message(const char* msg, bool invert);  
  
// Параметры RTTY из задачи расписания (TX.TXT поля 8/9).  
// Вызывать ДО vfo_prepare_grid — меняет ModeDesc (step_mHz, base_offset_mHz)  
// и длительность полубита.  
//   baud_x100 — скорость, бод x100 (4545 = 45.45); 0 = дефолт 45.45  
//   shift_hz  — разнос, Гц; <0 = инверсия mark/space; 0 = дефолт 170  
void rtty_set_params(uint16_t baud_x100, int16_t shift_hz);  
  
// Текущая инверсия (для tx_seq: знак shift из rtty_set_params).  
bool rtty_is_inverted(void);

// Безопасное окно для вывода на OLED во время RTTY: стоп-бит (>= 19.8 мс) на скорости <= 75 бод
bool rtty_display_window_ok(void);


