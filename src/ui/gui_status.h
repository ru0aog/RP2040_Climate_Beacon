// ============================================================================  
// src/ui/gui_status.h — телеметрия состояния TX для GUI-панели  
// ============================================================================  
#pragma once  
#include <stdint.h>  
#include <stdbool.h>  
  
void gui_status_init(void);  

// Вкл/выкл репортер [ST] (команда STMON)  
void gui_status_set_mon(bool on);  
bool gui_status_mon(void);  

// Вызывать из мод при смене передаваемого символа  
void gui_status_set_char(uint16_t ch, uint16_t idx, uint16_t total);  
void gui_status_progress(uint16_t* out_idx, uint16_t* out_total);

// Обратный отсчёт ожидания временного слота UTC (0 = ожидание окончено)
void gui_status_set_wait(uint32_t rem_sec);
uint32_t gui_status_wait_sec(void);

// Вызывать из beacon_state при смене состояния  
void gui_status_set_state(int st);  

// Периодический репортер — вызывать из loop1() (Core 1)  
void gui_status_poll(void);

