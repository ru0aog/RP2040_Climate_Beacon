// ============================================================================  
// climate.cpp — накопление и суточный сброс климатической телеметрии  
// Логика подзамеров/усреднения перенесена из climate_log.cpp RP2040_beacon.  
// ============================================================================  
  
#include "climate.h"  
#include "sensors.h"  
#include "rtc.h"  
#include "beacon_state.h"  
#include "diagnostics.h"  
#include "storage/file_manager.h"  
#include "storage/config_parser.h"   // hw_cfg.clim_sample_min  
#include "storage/file_manager.h"   // fm_file_table, fm_file_data, fm_file_write, FM_LOG  
#include "storage/flash_store.h"    // flash_store_request, FREQ_CONFIG  

extern HwConfig hw_cfg;  
  
// ----------------------------------------------------------------------------  
// Состояние  
// ----------------------------------------------------------------------------  
static ClimateSample s_buf[CLIM_MAX_SAMPLES];  
static uint8_t  s_count = 0;             // строк в буфере  
  
// Аккумулятор подзамеров  
static float    s_acc_t = 0, s_acc_p = 0, s_acc_h = 0;  
static uint8_t  s_sub_cnt = 0;  
static uint8_t  s_sub_valid = 0;         // подзамеров с валидными данными  
  
static uint32_t s_last_sub_ms  = 0;  
static uint32_t s_last_samp_ms = 0;  
  
// Статистика за период накопления  
static ClimateStats s_stats;  
static uint16_t     s_stat_n = 0;  
  
// Защита от дублей суточного сброса  
static uint16_t s_last_flush_day = 0xFFFF;   // день месяца последнего сброса  
static uint32_t s_flush_seq = 0;             // счётчик блоков LOG.TXT  
  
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
  
  ClimateSample s;  
  s.minute_of_day = rtc_minute_of_day();  
  s.temp_c    = s_acc_t / s_sub_valid;  
  s.press_hpa = s_acc_p / s_sub_valid;  
  s.humid_pct = s_acc_h / s_sub_valid;  
  
  s_acc_t = s_acc_p = s_acc_h = 0;  
  s_sub_cnt = s_sub_valid = 0;  
  
  // Буфер: при переполнении — сброс в LOG.TXT (аварийный, вне расписания)  
  if (s_count >= CLIM_MAX_SAMPLES) {  
    climate_flush();  
  }  
  s_buf[s_count++] = s;  
  
  // Статистика накопления  
  if (!s_stats.valid) {  
    s_stats.t_min = s_stats.t_max = s_stats.t_avg = s.temp_c;  
    s_stats.p_avg = s.press_hpa;  
    s_stats.h_avg = s.humid_pct;  
    s_stats.valid = true;  
    s_stat_n = 1;  
  } else {  
    if (s.temp_c < s_stats.t_min) s_stats.t_min = s.temp_c;  
    if (s.temp_c > s_stats.t_max) s_stats.t_max = s.temp_c;  
    s_stats.t_avg += (s.temp_c - s_stats.t_avg) / s_stat_n;  
    s_stats.p_avg += (s.press_hpa - s_stats.p_avg) / s_stat_n;  
    s_stats.h_avg += (s.humid_pct - s_stats.h_avg) / s_stat_n;  
    s_stat_n++;  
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
// Суточный сброс  
// ----------------------------------------------------------------------------  
bool climate_flush_due() {  
  if (!rt.rtc_time_valid || s_count == 0) return false;  
  
  uint16_t y; uint8_t mo, d, h, mi, se, wd;  
  if (!rtc_get_datetime(&y, &mo, &d, &h, &mi, &se, &wd)) return false;  
  
  // Окно сброса: CLIM_FLUSH_HOUR:CLIM_FLUSH_MIN .. +2 мин, один раз в сутки  
  if (h == CLIM_FLUSH_HOUR && mi >= CLIM_FLUSH_MIN && mi < CLIM_FLUSH_MIN + 2) {  
    if (s_last_flush_day != d) return true;  
  }  
  return false;  
}  
  
void climate_flush() {  
  if (s_count == 0) return;  
  
  uint16_t y; uint8_t mo, d, h, mi, se, wd;  
  rtc_get_datetime(&y, &mo, &d, &h, &mi, &se, &wd);  
  s_last_flush_day = d;  
  s_flush_seq++;  
  
  // Формируем блок: заголовок + строки CSV  
  // Читаем существующий LOG.TXT, дописываем блок в конец  
  uint32_t old_len = fm_file_size(FM_LOG);  
  const uint32_t cap = fm_file_max_size(FM_LOG);
  
  static uint8_t log_buf[64 * 1024];   // окно LOG.TXT целиком (RAM-диск)  
  if (old_len > cap - 4096) old_len = 0;  // переполнение → ротация с нуля  
  memcpy(log_buf, fm_file_data(FM_LOG), old_len);  
  
  int n = snprintf((char*)log_buf + old_len, cap - old_len,  
    "#BLK %lu %04u-%02u-%02u rows=%u\r\n",  
    (unsigned long)s_flush_seq, y, mo, d, s_count);  
  
  for (uint8_t i = 0; i < s_count && n > 0; i++) {  
    ClimateSample* s = &s_buf[i];  
    n += snprintf((char*)log_buf + old_len + n, cap - old_len - n,  
      "%04u,%.1f,%.1f,%.1f\r\n",  
      s->minute_of_day, s->temp_c, s->press_hpa, s->humid_pct);  
  }  
  
  fm_file_write(FM_LOG, log_buf, old_len + n);  
  flash_store_request(FREQ_CONFIG);   // образ диска → Flash из loop()  
  
  s_count = 0;  
  s_stats.valid = false;  
  s_stat_n = 0;  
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