// ============================================================================
// src/watchdog.cpp — контроль прогресса: каналы, дедлайны, кормление
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "watchdog.h"  
#include "diagnostics.h"  
#include <hardware/watchdog.h>  

extern bool debug_flag;   // определён в RP2040_CW_Beacon.cpp  

// ----------------------------------------------------------------------------  
// Состояние каналов  
// ----------------------------------------------------------------------------  
struct WdChanState {    
  uint32_t last_report_ms;   // millis() последнего отчёта    
  uint32_t deadline_ms;      // макс. интервал между отчётами; 0 = не контролируется    
  bool     suspended;        // временно не контролируется    
  bool     reported;         // сообщение о зависании уже выведено    
};    
  
static WdChanState s_ch[WD_CH_COUNT];  
static uint32_t    s_timeout_ms = 0;  
static bool        s_armed = false;  
  
// Дедлайны по умолчанию (мс)  
#define WD_DFL_MAIN_LOOP   2000    // loop() должен крутиться чаще 2 с  
#define WD_DFL_STATE       120000  // ни одно состояние не должно длиться > 2 мин  
                                   // (кроме SLEEP — он suspend'ит канал)  
#define WD_DFL_TX          500     // символы JTTY 32 мс — дедлайн с запасом  
#define WD_DFL_I2C         3000    // I2C-транзакция с таймаутами < 3 с  
#define WD_DFL_FLASH       10000   // стирание сектора ~45 мс, блок — с запасом  
  
// ----------------------------------------------------------------------------  
// API  
// ----------------------------------------------------------------------------  
void wd_init(uint32_t timeout_ms) {  
  memset(s_ch, 0, sizeof(s_ch));  
  
  s_ch[WD_CH_MAIN_LOOP].deadline_ms = WD_DFL_MAIN_LOOP;  
  s_ch[WD_CH_STATE].deadline_ms     = WD_DFL_STATE;  
  s_ch[WD_CH_TX].deadline_ms        = WD_DFL_TX;  
  s_ch[WD_CH_I2C].deadline_ms       = WD_DFL_I2C;  
  s_ch[WD_CH_FLASH].deadline_ms     = WD_DFL_FLASH;  
  
  // Каналы, неактивные в данный момент, подсистемы suspend'ят сами    
  s_ch[WD_CH_TX].suspended    = true;   // вне передачи    
  s_ch[WD_CH_I2C].suspended   = true;   // вне транзакции    
  s_ch[WD_CH_FLASH].suspended = true;   // вне транзакции    
  s_ch[WD_CH_STATE].suspended = true;   // wd_init идёт в конце setup(),  
                                        // автомат уже в ST_IDLE — канал  
                                        // разбудит первый переход в  
                                        // не-suspend состояние (wd_resume)  
  
  uint32_t now = millis();  
  for (uint8_t i = 0; i < WD_CH_COUNT; i++) s_ch[i].last_report_ms = now;  
  
  s_timeout_ms = timeout_ms;  
  watchdog_enable(timeout_ms, /*pause_on_debug*/ true);  
  s_armed = true;  
}  
  
void wd_report(WdChannel ch) {    
  if (ch >= WD_CH_COUNT) return;    
  s_ch[ch].last_report_ms = millis();    
  s_ch[ch].reported = false;   // канал ожил — следующее зависание снова напечатается    
}    
  
void wd_set_deadline(WdChannel ch, uint32_t deadline_ms) {  
  if (ch < WD_CH_COUNT) s_ch[ch].deadline_ms = deadline_ms;  
}  
  
void wd_suspend(WdChannel ch) {  
  if (ch < WD_CH_COUNT) s_ch[ch].suspended = true;  
}  
  
void wd_resume(WdChannel ch) {    
  if (ch < WD_CH_COUNT) {    
    s_ch[ch].suspended = false;    
    s_ch[ch].last_report_ms = millis();  // честный старт окна    
    s_ch[ch].reported = false;    
  }    
}    
  
// ----------------------------------------------------------------------------  
// Кормление: только если все активные каналы в пределах дедлайнов.  
// Зависший канал → watchdog не кормится → аппаратный сброс.  
// ----------------------------------------------------------------------------  
void wd_service() {  
  if (!s_armed) return;  
  
  uint32_t now = millis();  
  for (uint8_t i = 0; i < WD_CH_COUNT; i++) {  
    if (s_ch[i].suspended || s_ch[i].deadline_ms == 0) continue;  
    if ((uint32_t)(now - s_ch[i].last_report_ms) > s_ch[i].deadline_ms) {    
      // Канал завис — НЕ кормим. Печать один раз на канал —    
      // до срабатывания watchdog остаются миллисекунды, лог не забиваем.    
      if (debug_flag && !s_ch[i].reported) {    
        s_ch[i].reported = true;    
        Serial.printf("[WD] Канал %u завис (%lu мс > %lu мс) — сброс\n",    
                      i, (unsigned long)(now - s_ch[i].last_report_ms),    
                      (unsigned long)s_ch[i].deadline_ms);    
      }    
      return;    
    }    
  }  
  watchdog_update();  
}  
