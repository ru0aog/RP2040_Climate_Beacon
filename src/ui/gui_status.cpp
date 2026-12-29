// ============================================================================
// src/ui/gui_status.cpp — реализация телеметрии [ST] и счётчиков прогресса TX
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "gui_status.h"    
#include "../beacon_state.h"    
#include "../bt/bt_uart.h"
#include "../trx/tx_seq.h"    
#include "pico/stdlib.h"    
#include <Arduino.h>    
    
static bool     s_mon      = false;      
static int      s_state    = -1;      
static uint16_t s_ch       = 0, s_idx = 0, s_total = 0;      
static uint16_t s_rep_idx  = 0xFFFF;   // последний отрепортованный sym-индекс  
static uint32_t s_wait_sec = 0;        // остаток ожидания слота UTC (0 = нет)
static uint32_t s_rep_wait = 0xFFFFFFFFUL;
static uint32_t s_next_ms  = 0;      
    
#define GUI_ST_PERIOD_MS 200   // период репортера при активной TX    
    
void gui_status_init(void) { s_mon = false; s_state = -1; s_wait_sec = 0; }    
    
void gui_status_set_mon(bool on) { s_mon = on; }    
bool gui_status_mon(void) { return s_mon; }    
    
void gui_status_set_char(uint16_t ch, uint16_t idx, uint16_t total) {    
    s_ch = ch; s_idx = idx; s_total = total; s_wait_sec = 0;
}    

void gui_status_progress(uint16_t* out_idx, uint16_t* out_total) {
    if (out_idx)   *out_idx   = s_idx;
    if (out_total) *out_total = s_total;
}

void gui_status_set_wait(uint32_t rem_sec) {
    s_wait_sec = rem_sec;
}

uint32_t gui_status_wait_sec(void) { return s_wait_sec; }
    
void gui_status_set_state(int st) {      
    if (st == s_state) return;      
    s_state = st;      
    if (st != ST_TX_ACTIVE) { s_ch = 0; s_idx = 0; s_total = 0; s_wait_sec = 0; }      
    s_rep_idx  = 0xFFFF;               // новая посылка — репортим с нуля  
    s_rep_wait = 0xFFFFFFFFUL;
    if (s_mon)      
        g_cmd_io->printf("\n[ST] state=%d\n", st);  
}      
    
void gui_status_poll(void) {        
    if (!s_mon) return;        
  
    // Работа внешним ключом: rt.state остаётся ST_IDLE, но тракт наш.  
    // Репортим фронты захвата/освобождения — панель покажет "KEY".  
    static uint8_t s_key_rep = 0;  
    uint8_t key_tx = (rt.tx_owner == TX_OWNER_KEY);  
    if (key_tx != s_key_rep) {  
        s_key_rep = key_tx;  
        g_cmd_io->printf("\n[ST] state=%d mode=KEY\n",  
                      key_tx ? ST_TX_ACTIVE : ST_IDLE);  
    }  
  
    if (s_state != ST_TX_ACTIVE && s_state != ST_TX_PREPARE) return;           

    // Режим ожидания временного слота UTC (WSPR/FT8/FT4): репортим строго раз в секунду
    if (s_wait_sec > 0) {
        if (s_wait_sec == s_rep_wait) return;
        s_rep_wait = s_wait_sec;
        g_cmd_io->printf("\n[ST] state=6 mode=%s freq=%lu wait=%02lu:%02lu\n",
                      tx_seq_mode_name(),
                      (unsigned long)tx_seq_freq_hz(),
                      (unsigned long)(s_wait_sec / 60UL),
                      (unsigned long)(s_wait_sec % 60UL));
        return;
    }
    s_rep_wait = 0xFFFFFFFFUL;
  
    uint32_t now = to_ms_since_boot(get_absolute_time());      
    // Событийный репорт: s_idx сменился — шлём сразу, иначе быстрые  
    // моды (RTTY ~154 мс/код) теряют символы между периодами 200 мс.  
    if (s_idx != s_rep_idx) {  
        s_rep_idx = s_idx;  
        s_next_ms = now + 2000u;              // при неизменном символе — не чаще 1 раза в 2 с
    } else {  
        if ((int32_t)(now - s_next_ms) < 0) return;      
        s_next_ms = now + 2000u;      
    }  
    g_cmd_io->printf("\n[ST] state=%d mode=%s freq=%lu sym=%u/%u ch=U+%04X\n",  
                  s_state,      
                  tx_seq_mode_name(),      
                  (unsigned long)tx_seq_freq_hz(),      
                  (unsigned)s_idx, (unsigned)s_total, (unsigned)s_ch);      
}  

