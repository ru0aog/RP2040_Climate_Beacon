// ============================================================================
// src/power.cpp — реализация энергосбережения, ключей питания и реле ФНЧ
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================
  
#include "power.h"  
#include "beacon_state.h"  
#include "diagnostics.h"  
#include "watchdog.h"  
#include "scheduler.h"  
#include "rtc.h"  
#include "vfo/vfo.h"  
#include "vfo/si5351_driver.h"
#include "vfo/vfo_dds.h"  
#include "storage/config_parser.h"   // hw_cfg  
#include "board_init.h"            // device_SI, board_devices_table
#include "disp/oled.h"             // oled_get_pins
#include "pico/stdlib.h"  
  
extern HwConfig hw_cfg;  
  
// Период пробуждения для опроса RTC/расписания в SLEEP  
#define POWER_WAKE_TICK_MS   30000UL   // ~30 с  

// Защита от конфликтов: true, если GPIO занят обнаруженным I2C/OLED-устройством
static bool is_gpio_used_by_bus(int8_t pin) {
  if (pin < 0 || pin >= 30) return true;
  const uint8_t* dt = board_devices_table();
  if (dt) {
    for (uint8_t i = 0; i < 6; i++) {
      const uint8_t* d = dt + i * 5;
      if (d[0] != 0 && ((int8_t)d[2] == pin || (int8_t)d[3] == pin)) {
        return true;
      }
    }
  }
  uint8_t osda = 0, oscl = 0;
  if (oled_get_pins(&osda, &oscl) && ((int8_t)osda == pin || (int8_t)oscl == pin)) {
    return true;
  }
  return false;
}
  
// ----------------------------------------------------------------------------  
static inline void write_pwr_pin(int8_t pin, bool on) {
  if (is_gpio_used_by_bus(pin)) return;
  bool lvl = hw_cfg.pwr_invert ? !on : on;
  digitalWrite(pin, lvl ? HIGH : LOW);
  pinMode(pin, OUTPUT);
}

void power_set_amp(bool on) {
  write_pwr_pin(hw_cfg.pin_amp_act, on);
}

void power_set_si(bool on) {
  if (hw_cfg.pin_pwr_si < 0) return;
  if (hw_cfg.pwr_si_mode == 0) on = false;
  else if (hw_cfg.pwr_si_mode == 2) on = true;
  write_pwr_pin(hw_cfg.pin_pwr_si, on);
}

void power_set_ds(bool on) {
  if (hw_cfg.pin_pwr_ds < 0) return;
  if (hw_cfg.pwr_ds_mode == 0) on = false;
  else if (hw_cfg.pwr_ds_mode == 2) on = true;
  write_pwr_pin(hw_cfg.pin_pwr_ds, on);
}

void power_set_bm(bool on) {
  if (hw_cfg.pin_pwr_bm < 0) return;
  if (hw_cfg.pwr_bm_mode == 0) on = false;
  else if (hw_cfg.pwr_bm_mode == 2) on = true;
  write_pwr_pin(hw_cfg.pin_pwr_bm, on);
}

void power_set_gps(bool on) {
  if (hw_cfg.pin_pwr_gps < 0) return;
  if (hw_cfg.pwr_gps_mode == 0) on = false;
  else if (hw_cfg.pwr_gps_mode == 2) on = true;
  write_pwr_pin(hw_cfg.pin_pwr_gps, on);
}

void power_subband_off(void) {
  for (int i = 0; i < 4; i++) {
    int8_t p = hw_cfg.subband_pins[i];
    if (is_gpio_used_by_bus(p)) continue;
    digitalWrite(p, hw_cfg.subband_invert ? HIGH : LOW);
    pinMode(p, OUTPUT);
  }
}

void power_set_subband(uint32_t freq_hz) {
  // Определяем номер поддиапазона 1..4 по границам F1, F2, F3
  uint8_t band = 1;
  if (freq_hz > hw_cfg.subband_f3_hz)      band = 4;
  else if (freq_hz > hw_cfg.subband_f2_hz) band = 3;
  else if (freq_hz > hw_cfg.subband_f1_hz) band = 2;

  for (int i = 0; i < 4; i++) {
    int8_t p = hw_cfg.subband_pins[i];
    if (is_gpio_used_by_bus(p)) continue;
    bool bit_on = hw_cfg.subband_binary ? (((band >> i) & 1u) != 0)
                                        : ((i + 1) == band);
    bool lvl = hw_cfg.subband_invert ? !bit_on : bit_on;
    digitalWrite(p, lvl ? HIGH : LOW);
    pinMode(p, OUTPUT);
  }
}

// ----------------------------------------------------------------------------  
// Инициализация пинов в безопасное состояние  
// ----------------------------------------------------------------------------  
void power_init() {  
  power_set_amp(false);
  power_subband_off();
  power_set_si(hw_cfg.pwr_si_mode == 2);
  power_set_ds(hw_cfg.pwr_ds_mode == 2);
  power_set_bm(hw_cfg.pwr_bm_mode == 2);
  power_set_gps(hw_cfg.pwr_gps_mode == 2);
}  
  
// ----------------------------------------------------------------------------  
// IDLE: гашение ВЧ + парковка Core 1 + отсечка датчиков  
// ----------------------------------------------------------------------------  
void power_enter_idle() {  
  // 1. ВЧ-тракт и реле ФНЧ — тишина  
  vfo_key(false);  
  power_set_amp(false);  
  power_subband_off();
  
  // 2. DDS-бэкенд: снять gpout и припарковать Core 1.  
  //    power.cpp не знает внутреннее устройство DDS — только  
  //    публичные точки vfo_dds_release()/core_sync.  
  if (vfo_active_backend() == VFO_BACKEND_DDS) {  
    vfo_dds_release();   // gpout off + running=false, разгон pll_sys сохраняется  
    // Core 1 остаётся в loop1() и обслуживает запросы парковки —  
    // полного сна ядра нет, но дизер остановлен.  
  }  
  
  // 3. Датчики — обесточены между замерами (если топология позволяет)  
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
