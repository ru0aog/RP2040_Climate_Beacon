// ============================================================================  
// scheduler.cpp — матрица задач, проверка окон и интервалов  
// Перенос логики is_time_to_transmit() из RP2040_beacon, без зависимостей  
// от file_manager/si5351.  
// ============================================================================  
  
#include "scheduler.h"  
#include "rtc.h"  
#include "beacon_state.h"  
#include "diagnostics.h"  
#include "modes/mode_iface.h"   // MODE_JTTY/RTTY/RSID  
  
static TaskItem s_tasks[MAX_SCHEDULE_TASKS];  
  
// Последняя минута суток, когда задача уже срабатывала (защита от повторов  
// внутри одной минуты). -1 = не срабатывала.  
static int16_t s_last_fired[MAX_SCHEDULE_TASKS];  
  
// ----------------------------------------------------------------------------  
void scheduler_init() {  
  memset(s_tasks, 0, sizeof(s_tasks));  
  for (uint8_t i = 0; i < MAX_SCHEDULE_TASKS; i++) s_last_fired[i] = -1;  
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
static bool due_now(const TaskItem* t, uint16_t now_min) {  
  uint16_t s = (uint16_t)t->start_hour * 60 + t->start_min;  
  
  // Смещение внутри окна с учётом перехода через полночь  
  uint16_t off = (now_min >= s) ? (now_min - s) : (now_min + 1440 - s);  
  
  if (t->interval_min == 0) return (off == 0);   // разовая — ровно в start  
  return (off % t->interval_min) == 0;  
}  
  
// ----------------------------------------------------------------------------  
int8_t scheduler_check() {  
  // Расписание заморожено без достоверного времени (TIME_INVALID)  
  if (!rt.rtc_time_valid || rt.is_transmitting) return -1;  
  
  uint16_t y; uint8_t mo, d, h, mi, se, wd;  
  if (!rtc_get_datetime(&y, &mo, &d, &h, &mi, &se, &wd)) return -1;  
  
  uint16_t now_min = (uint16_t)h * 60 + mi;  
  
  for (uint8_t i = 0; i < MAX_SCHEDULE_TASKS; i++) {  
    TaskItem* t = &s_tasks[i];  
    if (!t->active) continue;  
  
    // Маска дней: 0 = каждый день; иначе бит wd (1..7)  
    if (t->days != 0 && !(t->days & (1 << wd))) continue;  
  
    if (!in_window(t, now_min)) continue;  
    if (!due_now(t, now_min))   continue;  
  
    // Одна минута — одно срабатывание (защита от повторного входа)  
    if (s_last_fired[i] == (int16_t)now_min) continue;  
    s_last_fired[i] = (int16_t)now_min;  
  
    return (int8_t)i;  
  }  
  return -1;  
}  
  
// ----------------------------------------------------------------------------  
int32_t scheduler_next_start_minute() {  
  if (!rt.rtc_time_valid) return -1;  
  
  uint16_t y; uint8_t mo, d, h, mi, se, wd;  
  if (!rtc_get_datetime(&y, &mo, &d, &h, &mi, &se, &wd)) return -1;  
  uint16_t now_min = (uint16_t)h * 60 + mi;  
  
  int32_t best = -1;  
  for (uint8_t i = 0; i < MAX_SCHEDULE_TASKS; i++) {  
    TaskItem* t = &s_tasks[i];  
    if (!t->active) continue;  
    if (t->days != 0 && !(t->days & (1 << wd))) continue;  
  
    uint16_t s = (uint16_t)t->start_hour * 60 + t->start_min;  
    // Ближайший старт сегодня (если ещё впереди) или завтра  
    int32_t cand = (s > now_min) ? (int32_t)s : (int32_t)s + 1440;  
    if (best < 0 || cand < best) best = cand;  
  }  
  return best;   // минуты от полуночи сегодня; >1440 = завтра  
}  
  
// ----------------------------------------------------------------------------  
void scheduler_print() {  
  Serial.println(F("=== Расписание передач ==="));  
  for (uint8_t i = 0; i < MAX_SCHEDULE_TASKS; i++) {  
    TaskItem* t = &s_tasks[i];  
    if (!t->active) continue;  
    const char* mn = (t->mode == MODE_JTTY) ? "JTTY" :  
                     (t->mode == MODE_RTTY) ? "RTTY" :  
                     (t->mode == MODE_RSID) ? "RSID" : "?";  
    Serial.printf("[TASK_%02d] mode=%s days=0x%02X %02u:%02u-%02u:%02u "    
                  "int=%umin freq=%lu Hz param=%u\n",    
                  i, mn, t->days,    
                  t->start_hour, t->start_min, t->end_hour, t->end_min,    
                  t->interval_min, (unsigned long)t->freq_hz, t->param);    
  }  
}  
