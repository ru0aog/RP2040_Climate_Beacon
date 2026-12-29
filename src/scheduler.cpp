// ============================================================================
// src/scheduler.cpp — матрица задач, проверка окон, интервалов и цепочек NEXT
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "scheduler.h"  
#include "rtc.h"  
#include "beacon_state.h"  
#include "diagnostics.h"  
#include "modes/mode_iface.h"   // MODE_JTTY/RTTY/RSID
#include "keyer.h"
  
static TaskItem s_tasks[MAX_SCHEDULE_TASKS];  
  
// Последняя минута суток, когда задача уже срабатывала (защита от повторов    
// внутри одной минуты — для сетки interval_min). -1 = не срабатывала.    
static int16_t s_last_fired[MAX_SCHEDULE_TASKS];    
  
// Последняя секунда суток срабатывания S-задачи (interval_sec).    
// Пауза от конца TX может истечь в той же минуте — поминутный    
// s_last_fired для S-режима не подходит. -1 = не срабатывала.    
static int32_t s_last_fired_sec[MAX_SCHEDULE_TASKS]; 

// Конец последней TX — секунды суток (0..86399). -1 = ещё не было TX.    
// Общий для всех задач: пауза считается от конца ЛЮБОЙ передачи.    
static int32_t  s_last_tx_end_s   = -1;   
static int8_t   s_chain_next_idx  = -1;   // индекс ожидающей NEXT-задачи (-1 = нет)
static uint32_t s_chain_ready_ms  = 0;    // время millis() старта NEXT-задачи

// ----------------------------------------------------------------------------  
void scheduler_init() {    
  memset(s_tasks, 0, sizeof(s_tasks));    
  for (uint8_t i = 0; i < MAX_SCHEDULE_TASKS; i++) {    
    s_last_fired[i]     = -1;    
    s_last_fired_sec[i] = -1;    
  }  
  s_last_tx_end_s  = -1;    
  s_chain_next_idx = -1;
  s_chain_ready_ms = 0;
} 
  
TaskItem* scheduler_tasks() { return s_tasks; }  
  
// ----------------------------------------------------------------------------  
// Попадает ли (hour:min) в окно задачи [start..end] включительно.  
// Окно через полночь: start > end → now >= start || now <= end.  
// ----------------------------------------------------------------------------  
static bool in_window(const TaskItem* t, uint16_t now_min) {  
  uint16_t s = (uint16_t)t->start_hour * 60 + t->start_min;  
  uint16_t e = (uint16_t)t->end_hour   * 60 + t->end_min;  
  
  if (s == e) return true;                    // окно «весь день»  
  if (s < e)  return (now_min >= s && now_min <= e);  
  return (now_min >= s || now_min <= e);      // через полночь  
}  
  
// ----------------------------------------------------------------------------  
// Должна ли задача сработать в минуту now_min.  
// Интервал отсчитывается от начала окна: start + k*interval <= now < start+(k+1)*interval.  
// Срабатывание — в первую минуту каждого интервала.  
// ----------------------------------------------------------------------------  
static bool due_now(const TaskItem* t, uint32_t now_sec) {    
  // Режим «активный маяк»: пауза interval_sec от конца предыдущей TX    
  if (t->interval_sec > 0) {    
    if (s_last_tx_end_s < 0) return true;        // первая TX — сразу в окне    
    uint32_t d = (now_sec >= (uint32_t)s_last_tx_end_s)    
               ? (now_sec - (uint32_t)s_last_tx_end_s)    
               : (now_sec + 86400UL - (uint32_t)s_last_tx_end_s);    
    return d >= t->interval_sec;    
  }    
    
  // Режим «ленивый маяк»: сетка минут от начала окна    
  uint16_t now_min = (uint16_t)(now_sec / 60);    
  uint16_t s = (uint16_t)t->start_hour * 60 + t->start_min;    
  uint16_t off = (now_min >= s) ? (now_min - s) : (now_min + 1440 - s);    
  if (t->interval_min == 0) return (off == 0);   // разовая — ровно в start    
  return (off % t->interval_min) == 0;    
}    
  
// ----------------------------------------------------------------------------  
int8_t scheduler_check() {  
  if (rt.is_transmitting || sysmode_get() != SYS_MODE_BEACON) return -1;

  // 1. Активное звено цепочки NEXT имеет приоритет и не требует ожидания минуты
  if (s_chain_next_idx >= 0 && s_chain_next_idx < MAX_SCHEDULE_TASKS) {
    TaskItem* nt = &s_tasks[s_chain_next_idx];
    if (!nt->active || !nt->is_next) {
      s_chain_next_idx = -1;
    } else if ((int32_t)(millis() - s_chain_ready_ms) >= 0) {
      int8_t fire = s_chain_next_idx;
      s_chain_next_idx = -1;
      return fire;
    } else {
      return -1; // ждём паузу между звеньями цепочки
    }
  }

  // 2. Обычные задачи по расписанию (требуют валидного RTC)
  if (!rt.rtc_time_valid) return -1;  
  
  uint16_t y; uint8_t mo, d, h, mi, se, wd;  
  if (!rtc_get_datetime(&y, &mo, &d, &h, &mi, &se, &wd)) return -1;  
  
  uint16_t now_min = (uint16_t)h * 60 + mi;    
  uint32_t now_sec = (uint32_t)h * 3600UL + (uint32_t)mi * 60UL + se;    
    
  for (uint8_t i = 0; i < MAX_SCHEDULE_TASKS; i++) {
    TaskItem* t = &s_tasks[i];  
    if (!t->active || t->is_next) continue;   // NEXT-задачи сами по времени не стартуют

  
    // Маска дней: 0 = каждый день; иначе бит wd (1..7)  
    if (t->days != 0 && !(t->days & (1 << wd))) continue;  
  
    if (!in_window(t, now_min)) continue;    
    if (!due_now(t, now_sec))   continue;
  
    // Защита от повторного входа между due_now и фактическим стартом TX    
    // (is_transmitting ещё не выставлен).    
    if (t->interval_sec > 0) {    
      // S-режим: дедупликация по секунде — пауза может истечь    
      // в той же минуте, что и предыдущее срабатывание    
      if (s_last_fired_sec[i] == (int32_t)now_sec) continue;    
      s_last_fired_sec[i] = (int32_t)now_sec;    
    } else {    
      // Сетка: одна минута — одно срабатывание    
      if (s_last_fired[i] == (int16_t)now_min) continue;    
      s_last_fired[i] = (int16_t)now_min;    
    }    
    
    return (int8_t)i; 
  }  
  return -1;  
}  

void scheduler_note_tx_end(uint32_t now_sec) {    
  s_last_tx_end_s = (int32_t)(now_sec % 86400UL);    
}

void scheduler_note_tx_done(int8_t task_idx, bool ok) {
  if (!ok || task_idx < 0 || task_idx + 1 >= MAX_SCHEDULE_TASKS) {
    s_chain_next_idx = -1;
    return;
  }
  TaskItem* nxt = &s_tasks[task_idx + 1];
  if (nxt->active && nxt->is_next) {
    uint32_t delay_ms = nxt->interval_sec ? ((uint32_t)nxt->interval_sec * 1000UL)
                                          : ((uint32_t)nxt->interval_min * 60000UL);
    s_chain_next_idx = (int8_t)(task_idx + 1);
    s_chain_ready_ms = millis() + delay_ms;
    Serial.printf("[SCHED] цепочка -> TASK_%02d через %lu мс\n",
                  (int)(task_idx + 1), (unsigned long)delay_ms);
  } else {
    s_chain_next_idx = -1;
  }
}


int32_t scheduler_last_tx_end_sec() { return s_last_tx_end_s; }  

// ----------------------------------------------------------------------------  
int32_t scheduler_next_start_minute() {  
  if (!rt.rtc_time_valid) return -1;  
  
  uint16_t y; uint8_t mo, d, h, mi, se, wd;  
  if (!rtc_get_datetime(&y, &mo, &d, &h, &mi, &se, &wd)) return -1;  
  uint16_t now_min = (uint16_t)h * 60 + mi;  
  
  int32_t best = -1;  
  for (uint8_t i = 0; i < MAX_SCHEDULE_TASKS; i++) {  
    TaskItem* t = &s_tasks[i];  
    if (!t->active || t->is_next) continue;  
    if (t->days != 0 && !(t->days & (1 << wd))) continue;  
  
    uint16_t s = (uint16_t)t->start_hour * 60 + t->start_min;      
    uint16_t e = (uint16_t)t->end_hour   * 60 + t->end_min;      
  
    // Режим «пауза»: следующий старт = конец последней TX + interval_sec.    
    // TX ещё не было → старт сразу при входе в окно → ближайший = сейчас.    
    if (t->interval_sec > 0) {    
      int32_t cand;    
      if (s_last_tx_end_s < 0) {        
        // TX ещё не было → старт при входе в окно: сейчас, если в окне,        
        // иначе — ближайшее открытие окна (сегодня или завтра)        
        cand = in_window(t, now_min) ? (int32_t)now_min        
             : (s > now_min) ? (int32_t)s : (int32_t)s + 1440;        
      } else {
        uint32_t nxt = (uint32_t)s_last_tx_end_s + t->interval_sec;        
        cand = (int32_t)(nxt / 60UL);                  // минуты суток (+сутки)        
        // Пауза уже истекла → старт «сейчас», а не в прошлом  
        if (cand < (int32_t)now_min && in_window(t, now_min)) cand = (int32_t)now_min;
        // Если пауза истекает вне окна — реальный старт не раньше    
        // ближайшего открытия окна (сегодня или завтра)    
        uint16_t cand_min = (uint16_t)(cand % 1440);    
        if (!in_window(t, cand_min)) {    
          int32_t ws = (s > now_min) ? (int32_t)s : (int32_t)s + 1440;    
          if (ws > cand) cand = ws;    
        }    
      }      
      if (best < 0 || cand < best) best = cand;    
      continue;    
    }  
  
    // Смещение now внутри окна (как в due_now, с учётом полночи)    
    uint16_t off = (now_min >= s) ? (now_min - s) : (now_min + 1440 - s);    
  
    // now внутри окна? (для s<=e: s<=now<=e; для окна через полночь: now>=s || now<=e)  
    bool in_window = (s == e) ? true                            // «весь день» — как в in_window()  
                    : (s < e) ? (now_min >= s && now_min <= e)    
                              : (now_min >= s || now_min <= e);
  
    int32_t cand;  
    if (!in_window) {  
      // Окно ещё не началось (или уже кончилось): старт сегодня или завтра  
      cand = (s > now_min) ? (int32_t)s : (int32_t)s + 1440;  
    } else if (t->interval_min == 0) {  
      cand = (int32_t)s + 1440;   // разовая в start уже прошла — завтра  
    } else {  
      uint16_t k = off / t->interval_min;  
      uint32_t next = (uint32_t)s + (uint32_t)(k + 1) * t->interval_min;  
      uint16_t win_len = (e > s) ? (uint16_t)(e - s)    
                        : (e < s) ? (uint16_t)(1440 - s + e)    
                        : 1440;   // s == e — «весь день»
      if (next - s <= win_len) {    
        cand = (int32_t)next;          // next может быть >=1440 — это «завтра», легально    
      } else {    
        cand = (int32_t)s + 1440;    
      }
    }
    if (best < 0 || cand < best) best = cand;  
  }  
  return best;   // минуты от полуночи сегодня; >1440 = завтра  
}  

// ----------------------------------------------------------------------------    
// Секунды до ближайшего срабатывания — для cmd_sched (точный обратный отсчёт).    
// ----------------------------------------------------------------------------    
int32_t scheduler_next_due_sec() {    
  if (!rt.rtc_time_valid) return -1;    
  uint16_t y; uint8_t mo, d, h, mi, sec, wd;    
  if (!rtc_get_datetime(&y, &mo, &d, &h, &mi, &sec, &wd)) return -1;    
  uint16_t now_min   = (uint16_t)h * 60 + mi;    
  uint32_t now_sec_d = (uint32_t)h * 3600UL + (uint32_t)mi * 60UL + sec;    
  
  int32_t best = -1;    
  for (uint8_t i = 0; i < MAX_SCHEDULE_TASKS; i++) {    
    TaskItem* t = &s_tasks[i];    
    if (!t->active || t->is_next) continue;    
    if (t->days && !(t->days & (1u << wd))) continue;
  
    uint16_t s = (uint16_t)t->start_hour * 60 + t->start_min;    
    uint16_t e = (uint16_t)t->end_hour   * 60 + t->end_min;    
    int32_t cand = -1;    
  
    if (t->interval_sec) {    
      // ---- S-режим: пауза от конца предыдущей TX ----    
      if (s_last_tx_end_s < 0) {    
        // TX ещё не было → старт при входе в окно    
        if (in_window(t, now_min)) {    
          cand = 0;                                   // уже пора    
        } else {    
          uint32_t open_s = (uint32_t)s * 60UL;       // открытие окна, сек суток    
          cand = (open_s > now_sec_d) ? (int32_t)(open_s - now_sec_d)    
                                      : (int32_t)(open_s + 86400UL - now_sec_d);    
        }    
      } else {    
        uint32_t due = ((uint32_t)s_last_tx_end_s + t->interval_sec) % 86400UL;  
        // elapsed — та же формула, что в due_now (с переходом через полночь)  
        uint32_t elapsed = (now_sec_d >= (uint32_t)s_last_tx_end_s)  
                         ? (now_sec_d - (uint32_t)s_last_tx_end_s)  
                         : (now_sec_d + 86400UL - (uint32_t)s_last_tx_end_s);  
        if (elapsed >= t->interval_sec) {
          cand = in_window(t, now_min) ? 0    
                 : (int32_t)(((s * 60UL) > now_sec_d)    
                             ? (s * 60UL - now_sec_d)    
                             : (s * 60UL + 86400UL - now_sec_d));    
        } else {      
          uint32_t delta = t->interval_sec - elapsed;   // wrap-безопасно  
          // истечение паузы должно попасть в окно — иначе ждём открытия      
          uint16_t due_min = (uint16_t)((due / 60UL) % 1440UL);      
          cand = in_window(t, due_min) ? (int32_t)delta      
                 : (int32_t)(((s * 60UL) > now_sec_d)      
                             ? (s * 60UL - now_sec_d)      
                             : (s * 60UL + 86400UL - now_sec_d));      
        }
      }    
    } else {    
      // ---- Сетка: ближайший слот start + k*interval ----    
      if (in_window(t, now_min)) {    
        uint16_t off = (now_min >= s) ? (uint16_t)(now_min - s)    
                                    : (uint16_t)(now_min + 1440 - s);    
        if (t->interval_min == 0) {    
          cand = (off == 0) ? 0 : -1;                 // разовая — только в start    
        } else {    
          uint32_t next = (uint32_t)s + (uint32_t)(off / t->interval_min + 1)    
                                        * t->interval_min;    
          uint16_t e2 = (e > s) ? e : (uint16_t)(e + 1440);    
          uint16_t s2 = s;    
          if (next - s2 <= (uint32_t)(e2 - s2))    
            cand = (int32_t)(next * 60UL - now_sec_d);    
        }    
      }    
      if (cand < 0) {    
        // вне окна / окно исчерпано → ближайшее открытие    
        uint32_t open_s = (uint32_t)s * 60UL;    
        cand = (open_s > now_sec_d) ? (int32_t)(open_s - now_sec_d)    
                                    : (int32_t)(open_s + 86400UL - now_sec_d);    
      }    
    }    
    if (best < 0 || cand < best) best = cand;    
  }    
  return best;    
}    

uint32_t scheduler_next_task_freq_hz() {
  // 1. Если сейчас взведено следующее звено цепочки NEXT — показываем его частоту
  if (s_chain_next_idx >= 0 && s_chain_next_idx < MAX_SCHEDULE_TASKS) {
    TaskItem* nt = &s_tasks[s_chain_next_idx];
    if (nt->active && nt->freq_hz > 0) return nt->freq_hz;
  }

  // 2. Если RTC валиден — ищем активную задачу с минимальным временем до старта
  if (rt.rtc_time_valid) {
    uint16_t y; uint8_t mo, d, h, mi, sec, wd;
    if (rtc_get_datetime(&y, &mo, &d, &h, &mi, &sec, &wd)) {
      uint16_t now_min   = (uint16_t)h * 60 + mi;
      uint32_t now_sec_d = (uint32_t)h * 3600UL + (uint32_t)mi * 60UL + sec;
      int32_t  best_sec  = -1;
      uint32_t best_freq = 0;

      for (uint8_t i = 0; i < MAX_SCHEDULE_TASKS; i++) {
        TaskItem* t = &s_tasks[i];
        if (!t->active || t->is_next || t->freq_hz == 0) continue;
        if (t->days && !(t->days & (1u << wd))) continue;

        uint16_t s = (uint16_t)t->start_hour * 60 + t->start_min;
        uint16_t e = (uint16_t)t->end_hour   * 60 + t->end_min;
        int32_t cand = -1;

        if (t->interval_sec) {
          if (s_last_tx_end_s < 0) {
            cand = in_window(t, now_min) ? 0
                 : (int32_t)(((s * 60UL) > now_sec_d) ? (s * 60UL - now_sec_d)
                                                      : (s * 60UL + 86400UL - now_sec_d));
          } else {
            uint32_t due = ((uint32_t)s_last_tx_end_s + t->interval_sec) % 86400UL;
            uint32_t elapsed = (now_sec_d >= (uint32_t)s_last_tx_end_s)
                             ? (now_sec_d - (uint32_t)s_last_tx_end_s)
                             : (now_sec_d + 86400UL - (uint32_t)s_last_tx_end_s);
            if (elapsed >= t->interval_sec) {
              cand = in_window(t, now_min) ? 0
                   : (int32_t)(((s * 60UL) > now_sec_d) ? (s * 60UL - now_sec_d)
                                                        : (s * 60UL + 86400UL - now_sec_d));
            } else {
              uint32_t delta = t->interval_sec - elapsed;
              uint16_t due_min = (uint16_t)((due / 60UL) % 1440UL);
              cand = in_window(t, due_min) ? (int32_t)delta
                   : (int32_t)(((s * 60UL) > now_sec_d) ? (s * 60UL - now_sec_d)
                                                        : (s * 60UL + 86400UL - now_sec_d));
            }
          }
        } else {
          if (in_window(t, now_min)) {
            uint16_t off = (now_min >= s) ? (uint16_t)(now_min - s)
                                        : (uint16_t)(now_min + 1440 - s);
            if (t->interval_min == 0) {
              cand = (off == 0) ? 0 : -1;
            } else {
              uint32_t next = (uint32_t)s + (uint32_t)(off / t->interval_min + 1) * t->interval_min;
              uint16_t e2 = (e > s) ? e : (uint16_t)(e + 1440);
              if (next - s <= (uint32_t)(e2 - s))
                cand = (int32_t)(next * 60UL - now_sec_d);
            }
          }
          if (cand < 0) {
            uint32_t open_s = (uint32_t)s * 60UL;
            cand = (open_s > now_sec_d) ? (int32_t)(open_s - now_sec_d)
                                        : (int32_t)(open_s + 86400UL - now_sec_d);
          }
        }
        if (best_sec < 0 || cand < best_sec) {
          best_sec  = cand;
          best_freq = t->freq_hz;
        }
      }
      if (best_freq > 0) return best_freq;
    }
  }

  // 3. Резерв (если RTC не установлен или нет задач на сегодня): первая активная задача в таблице
  for (uint8_t i = 0; i < MAX_SCHEDULE_TASKS; i++) {
    if (s_tasks[i].active && s_tasks[i].freq_hz > 0) return s_tasks[i].freq_hz;
  }
  return 0;
}

// ----------------------------------------------------------------------------  
void scheduler_print() {  

  Serial.println(F("=== Расписание передач ==="));  
  for (uint8_t i = 0; i < MAX_SCHEDULE_TASKS; i++) {  
    TaskItem* t = &s_tasks[i];  
    if (!t->active) continue;  
    const char* mn = (t->mode == MODE_JTTY)      ? "JTTY" :  
                     (t->mode == MODE_RTTY)      ? "RTTY" :  
                     (t->mode == MODE_RSID)      ? "RSID" :  
                     (t->mode == MODE_CW)        ? "CW"   :
                     (t->mode == MODE_HELL)      ? "HELL" :
                     (t->mode == MODE_WHELL)     ? "WHEL" :
                     (t->mode == MODE_AX25)      ? "AX25" :
                     (t->mode == MODE_OLIVIA)    ? "OLIV" :
                     (t->mode == MODE_CONTESTIA) ? "CONT" :
                     (t->mode == MODE_MFSK16)    ? "MFSK" :
                     (t->mode == MODE_THOR)      ? "THOR" :
                     (t->mode == MODE_NAVTEX)    ? "NVTX" :
                     (t->mode == MODE_DOMINOEX)  ? "DOMX" :
                     (t->mode == MODE_FSQ)       ? "FSQ"  :
                     (t->mode == MODE_IFKP)      ? "IFKP" :
                     (t->mode == MODE_WSPR)      ? "WSPR" :
                     (t->mode == MODE_QRSS)      ? "QRSS" :
                     (t->mode == MODE_FT8)       ? "FT8"  :
                     (t->mode == MODE_PSK31)     ? "PSK"  :
                     (t->mode == MODE_SSTV)      ? "SSTV" : "?";
    if (t->is_next)
      Serial.printf("[TASK_%02d] mode=%-4s trigger=NEXT delay=S%lus freq=%lu Hz param=%lu custom_msg=%uB\n",
                    i, mn, (unsigned long)t->interval_sec, (unsigned long)t->freq_hz,
                    (unsigned long)t->param, (unsigned)t->msg_len);
    else if (t->interval_sec)    
      Serial.printf("[TASK_%02d] mode=%-4s days=0x%02X %02u:%02u-%02u:%02u "      
                    "int=S%lus freq=%lu Hz param=%lu custom_msg=%uB\n",      
                    i, mn, t->days,      
                    t->start_hour, t->start_min, t->end_hour, t->end_min,      
                    (unsigned long)t->interval_sec, (unsigned long)t->freq_hz, (unsigned long)t->param, (unsigned)t->msg_len);      
    else    
      Serial.printf("[TASK_%02d] mode=%-4s days=0x%02X %02u:%02u-%02u:%02u "      
                    "int=%umin freq=%lu Hz param=%lu custom_msg=%uB\n",      
                    i, mn, t->days,      
                    t->start_hour, t->start_min, t->end_hour, t->end_min,      
                    t->interval_min, (unsigned long)t->freq_hz, (unsigned long)t->param, (unsigned)t->msg_len);  
  }  
}  

