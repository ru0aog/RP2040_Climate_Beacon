// ============================================================================  
// power.cpp — реализация энергосбережения  
// ============================================================================  
  
#include "power.h"  
#include "beacon_state.h"  
#include "diagnostics.h"  
#include "watchdog.h"  
#include "scheduler.h"  
#include "climate.h"  
#include "sensors.h"  
#include "rtc.h"  
#include "vfo/vfo.h"  
#include "vfo/si5351_driver.h"  
#include "storage/config_parser.h"   // hw_cfg  
#include "board_init.h"            // device_SI  
#include "pico/stdlib.h"  
  
extern HwConfig hw_cfg;  
  
// Период пробуждения для опроса RTC/расписания в SLEEP  
#define POWER_WAKE_TICK_MS   30000UL   // ~30 с  
  
// ----------------------------------------------------------------------------  
// Инициализация пинов в безопасное состояние  
// ----------------------------------------------------------------------------  
void power_init() {  
  // AMP — выключен аппаратно (подтяжка к OFF на плате) + программно  
  if (hw_cfg.pin_amp_act >= 0) {  
    digitalWrite(hw_cfg.pin_amp_act, LOW);  
    pinMode(hw_cfg.pin_amp_act, OUTPUT);  
  }  
  // Отсечки — модули обесточены до первого использования  
  if (hw_cfg.pin_pwr_si >= 0) {  
    digitalWrite(hw_cfg.pin_pwr_si, LOW);  
    pinMode(hw_cfg.pin_pwr_si, OUTPUT);  
  }  
  if (hw_cfg.pin_pwr_bm >= 0 && sensors_power_switchable()) {  
    digitalWrite(hw_cfg.pin_pwr_bm, LOW);  
    pinMode(hw_cfg.pin_pwr_bm, OUTPUT);  
  }  
  // PIN_PWR_DS (RTC) — НЕ трогаем: DS3231 не отключается (V2.3)  
}  
  
// ----------------------------------------------------------------------------  
// IDLE: гашение ВЧ + парковка Core 1 + отсечка датчиков  
// ----------------------------------------------------------------------------  
void power_enter_idle() {  
  // 1. ВЧ-тракт — тишина  
  vfo_key(false);  
  if (hw_cfg.pin_amp_act >= 0) digitalWrite(hw_cfg.pin_amp_act, LOW);  
  
  // 2. DDS-бэкенд: снять boost и припарковать Core 1.  
  //    power.cpp не знает внутреннее устройство DDS — только  
  //    публичные точки vfo_dds_release()/core_sync.  
  if (vfo_active_backend() == VFO_BACKEND_DDS) {  
    extern void vfo_dds_release(void);  
    vfo_dds_release();              // tonegen_key(false) + clk_boost_exit  
    // Core 1 остаётся в loop1() и обслуживает запросы парковки —  
    // полного сна ядра нет, но MASH-дизер остановлен.  
  }  
  
  // 3. Датчики — обесточены между замерами (если топология позволяет)  
  if (sensors_power_switchable()) sensors_power_off();  
}  
  
// ----------------------------------------------------------------------------  
// Бюджет сна: минимум из ближайших событий  
// ----------------------------------------------------------------------------  
uint32_t power_sleep_budget_ms() {  
  uint32_t budget = POWER_WAKE_TICK_MS;   // потолок — тик опроса RTC  
  
  // Ближайший старт передачи  
  int32_t next_min = scheduler_next_start_minute();  
  if (next_min >= 0) {  
    uint16_t y; uint8_t mo, d, h, mi, se, wd;  
    if (rtc_get_datetime(&y, &mo, &d, &h, &mi, &se, &wd)) {  
      int32_t now_min = (int32_t)h * 60 + mi;  
      int32_t delta_min = next_min - now_min;  
      if (delta_min <= 0) return 0;                    // событие наступило  
      uint32_t ms = (uint32_t)delta_min * 60000UL;  
      // Просыпаемся за 1 минуту до старта — на подготовку TX_PREPARE  
      if (ms > 60000UL) ms -= 60000UL; else return 0;  
      if (ms < budget) budget = ms;  
    }  
  }  
  
  // Климат-замер: если подзамер просрочен — не спим  
  // (точный расчёт оставляем climate_update() — он сам решит)  
  
  return budget;  
}  
  
// ----------------------------------------------------------------------------  
// Условия разрешения SLEEP (спецификация V2.3)  
// ----------------------------------------------------------------------------  
bool power_sleep_allowed() {  
  if (rt.usb_connected)    return false;   // USB — сон запрещён  
  if (rt.is_transmitting)  return false;  
  if (rt.config_pending)   return false;   // неприменённая конфигурация  
  if (!rt.rtc_time_valid)  return false;   // без времени расписание мертво —  
                                         // спим только короткими тиками  
  return true;  
}  
  
// ----------------------------------------------------------------------------  
// SLEEP: блокирующий WFI-цикл до ближайшего события  
// ----------------------------------------------------------------------------  
bool power_enter_sleep() {  
  if (!power_sleep_allowed()) return false;  
  
  // Полная отсечка периферии сверх IDLE  
  power_enter_idle();  
  if (vfo_active_backend() == VFO_BACKEND_SI5351 || device_SI[0] == 1) {  
    si5351_power_off();  
  }  
  
  // Канал состояний watchdog — сон дольше дедлайна, это норма  
  wd_suspend(WD_CH_STATE);  
  
  uint32_t budget = power_sleep_budget_ms();    
  uint32_t sleep_t0 = millis();   // локальная — сбрасывается при каждом входе  
  uint32_t slept = 0;    
    
  while (slept < budget) {    
    // Прерывания будят из WFI: тикер, UART, RTC-аларм (если заведён)    
    __wfi();    
    
    // Проснулись — проверяем, не пора ли выходить    
    // (точного таймера сна нет: WFI будит любой IRQ; считаем по millis)    
    slept = millis() - sleep_t0;    
    
    // USB подключился во время сна — немедленный выход    
    if (rt.usb_connected) break;    
  }    
  
  power_wake();  
  return true;  
}  
  
// ----------------------------------------------------------------------------  
// Пробуждение  
// ----------------------------------------------------------------------------  
void power_wake() {  
  wd_resume(WD_CH_STATE);  
  
  // Si5351: питание вернуть, но init — только когда VFO его запросит  
  // (si_init() сам вызовет si5351_power_on() при prepare_grid/start)  
  if (device_SI[0] == 1 && hw_cfg.pin_pwr_si >= 0) {  
    si5351_power_on();  
  }  
  
  // Датчики остаются обесточенными — sensors_measure() сам включит  
  // RTC не отключался — время актуально  
}  
