// ============================================================================  
// src/sensors/climate.cpp — накопление и суточный сброс климатической телеметрии  
// Логика подзамеров/усреднения перенесена из climate_log.cpp RP2040_beacon.  
// ============================================================================  
  
#include "climate.h"  
#include "sensors.h"  
#include "../rtc.h"  
#include "../beacon_state.h"  
#include "../diagnostics.h"  
#include "../storage/file_manager.h"  
#include "../storage/config_parser.h"   // hw_cfg.clim_sample_min  
#include "../storage/flash_store.h"    // flash_store_request, FREQ_CONFIG  
#include "../storage/log_ring.h"   // log_ring_append    

extern HwConfig hw_cfg;  
  
// ----------------------------------------------------------------------------  
// Состояние  
// ----------------------------------------------------------------------------  
static uint8_t  s_count = 0;             // замеров в периоде статистики    
  
// Аккумулятор подзамеров  
static float    s_acc_t = 0, s_acc_p = 0, s_acc_h = 0;  
static uint8_t  s_sub_cnt = 0;  
static uint8_t  s_sub_valid = 0;         // подзамеров с валидными данными  
  
static uint32_t s_last_sub_ms  = 0;  
static uint32_t s_last_samp_ms = 0;  
  
// Статистика за период накопления  
static ClimateStats s_stats;  
static uint16_t     s_stat_n = 0;  
  
// ----------------------------------------------------------------------------  
// Подзамер: опрос датчиков, накопление в аккумулятор  
// ----------------------------------------------------------------------------  
static void climate_poll_sensors() {  
  SensorData d;  
  if (!sensors_measure(&d)) return;  
  
  if (!isnan(d.temp_c))    s_acc_t += d.temp_c;  
  if (!isnan(d.press_hpa)) s_acc_p += d.press_hpa;  
  if (!isnan(d.humid_pct)) s_acc_h += d.humid_pct;  
  s_sub_valid++;  
  s_sub_cnt++;  
}  
  
// ----------------------------------------------------------------------------  
// Полный замер: среднее из подзамеров → строка буфера + статистика  
// ----------------------------------------------------------------------------  
void climate_take_sample() {  
  if (s_sub_valid == 0) { s_sub_cnt = 0; return; }  
  
  float t_c = s_acc_t / s_sub_valid;    
  float p   = s_acc_p / s_sub_valid;    
  float h   = s_acc_h / s_sub_valid;    
    
  s_acc_t = s_acc_p = s_acc_h = 0;    
  s_sub_cnt = s_sub_valid = 0;    
  s_count++;    
    
  // Запись в кольцевой лог: во время TX уйдёт в deferred-очередь    
  // log_ring и доедет после TXSTOP — замер не теряется.    
  log_ring_append(    
    (int16_t)(analogReadTemp() * 10.0f),          // CPU, °C×10    
    rtc_temperature_x10(),                        // DS3231, °C×10    
    (int16_t)(t_c * 10.0f),                       // климат, °C×10    
    (uint16_t)(p * 10.0f),                        // гПа×10    
    (uint16_t)(h * 10.0f));                       // %×10    
  
  // Статистика накопления    
  if (!s_stats.valid) {    
    s_stats.t_min = s_stats.t_max = s_stats.t_avg = t_c;    
    s_stats.p_avg = p;    
    s_stats.h_avg = h;    
    s_stats.valid = true;    
    s_stat_n = 1;    
  } else {    
    if (t_c < s_stats.t_min) s_stats.t_min = t_c;    
    if (t_c > s_stats.t_max) s_stats.t_max = t_c;    
    s_stat_n++;    
    s_stats.t_avg += (t_c - s_stats.t_avg) / s_stat_n;    
    s_stats.p_avg += (p   - s_stats.p_avg) / s_stat_n;    
    s_stats.h_avg += (h   - s_stats.h_avg) / s_stat_n;      
  }      
}    
    
// ----------------------------------------------------------------------------    
// Периодический вызов    
// ----------------------------------------------------------------------------  
void climate_init() {  
  s_count = 0;  
  s_stats.valid = false;  
  s_stat_n = 0;  
  s_last_sub_ms = s_last_samp_ms = millis();  
}  
  
void climate_update() {  
  // Во время передачи замеры пропускаются, аккумулятор сбрасывается  
  if (rt.is_transmitting) {  
    s_last_sub_ms = s_last_samp_ms = millis();  
    s_acc_t = s_acc_p = s_acc_h = 0;  
    s_sub_cnt = s_sub_valid = 0;  
    return;  
  }  
  
  uint8_t interval_min = hw_cfg.clim_sample_min;  
  if (interval_min == 0) interval_min = 10;  
  uint32_t sample_ms = (uint32_t)interval_min * 60UL * 1000UL;  
  uint32_t sub_ms = sample_ms / CLIM_SUB_SAMPLES;  
  if (sub_ms == 0) sub_ms = 1;  
  
  uint32_t now = millis();  
  
  if ((uint32_t)(now - s_last_sub_ms) >= sub_ms) {  
    s_last_sub_ms = now;  
    climate_poll_sensors();  
  }  
  if ((uint32_t)(now - s_last_samp_ms) >= sample_ms) {  
    s_last_samp_ms = now;  
    climate_take_sample();  
  }  
}  
  
// ----------------------------------------------------------------------------  
const ClimateStats* climate_stats()  { return &s_stats; }  
uint8_t climate_sample_count()       { return s_count; }  

// Пора ли делать полный замер (для автомата состояний)  
bool climate_sample_due() {  
  if (rt.is_transmitting) return false;  
  uint8_t interval_min = hw_cfg.clim_sample_min;  
  if (interval_min == 0) interval_min = 10;  
  return (uint32_t)(millis() - s_last_samp_ms) >= (uint32_t)interval_min * 60000UL;  
}  