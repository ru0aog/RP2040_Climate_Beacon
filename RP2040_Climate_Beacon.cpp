// ============================================================================  
// RP2040_Climate_Beacon.cpp — метео-маяк JTTY на RP2040  
// Спецификация V2.3. GPLv3.  
//  
// Автономный КВ-маяк: JTTY-передачи по расписанию от DS3231,  
// метеотелеметрия AHT20+BMP280, ВЧ-генератор PIO-DDS или Si5351,  
// конфигурация через виртуальный USB-диск FAT12.  
// ============================================================================  
  
#include <Arduino.h>
#include <Adafruit_TinyUSB.h>   // TinyUSBDevice, usb_msc  
#include "src/config.h"  
#include "src/diagnostics.h"  
#include "src/beacon_state.h"  
#include "src/watchdog.h"  
#include "src/sensors.h"  
#include "src/climate.h"  
#include "src/board_init.h"
#include "src/led.h"
#include "src/power.h" 
#include "src/rtc.h"  
#include "src/scheduler.h"  
#include "src/serial_cmd.h"
#include "src/modes/mode_iface.h"  
#include "src/modes/jtty_codec.h"
#include "src/modes/jtty.h"
#include "src/storage/flash_store.h"  
#include "src/storage/file_manager.h"  
#include "src/storage/config_parser.h"
#include "src/trx/core_sync.h"
#include "src/vfo/vfo_iface.h"  
#include "src/vfo/vfo.h"
  
// ----------------------------------------------------------------------------  
// Глобальные объекты  
// ----------------------------------------------------------------------------  
extern BeaconRuntime rt;      // определён в beacon_state.cpp  
extern HwConfig      hw_cfg;  // определён в config_parser.cpp  
extern TxConfig      tx_cfg;  // определён в config_parser.cpp  
bool          debug_flag = true;   // до загрузки SET.TXT — отладка включена  
  
// ----------------------------------------------------------------------------  
// Служебные переменные автомата  
// ----------------------------------------------------------------------------  
static const Mode* s_mode = nullptr;      // активная мода сеанса  
static int8_t      s_tx_task = -1;        // задача расписания в работе  
static uint32_t    s_idle_enter_ms = 0;   // метка входа в IDLE (для SLEEP)  
  
// ============================================================================  
// Формирование JTTY-отчёта (по образцу RP2040_beacon)  
// ============================================================================  
static void build_tx_message(char* buf, uint8_t buf_size) {  
  char tele[48];  
  SensorData d;  
  sensors_measure(&d);  
  sensors_telemetry(&d, tele, sizeof(tele));  
  
  const ClimateStats* st = climate_stats();  
  char stat[48] = "";  
  if (st->valid) {  
    snprintf(stat, sizeof(stat), " TMIN=%.1f TMAX=%.1f PAVG=%.0f",  
             st->t_min, st->t_max, st->p_avg * 0.75006f);  
  }  
  snprintf(buf, buf_size, "DE %s/B %s %s%s OVER",    
           tx_cfg.callsign.c_str(), tx_cfg.qth.c_str(), tele, stat);    
}  
  
// ============================================================================  
// Обработчики состояний  
// ============================================================================  
static void st_idle() {    
  if (s_idle_enter_ms == 0) s_idle_enter_ms = millis();  // метка входа в IDLE  
  // 1. Расписание — высший приоритет    
  int8_t task = scheduler_check();    
  if (task >= 0) {    
    s_tx_task = task;    
    s_idle_enter_ms = 0;  
    beacon_set_state(ST_TX_PREPARE);    
    return;    
  }    
  // 2. Суточный сброс климата    
  if (climate_flush_due()) {    
    s_idle_enter_ms = 0;  
    beacon_set_state(ST_LOG_FLUSH);    
    return;    
  }    
  // 3. Климатический замер    
  if (climate_sample_due()) {    
    s_idle_enter_ms = 0;  
    beacon_set_state(ST_MEASURE);    
    return;    
  }    
  // 4. Сон — если разрешён и есть бюджет    
  if (s_idle_enter_ms == 0) s_idle_enter_ms = millis();   // метка входа в IDLE  
  if (power_sleep_allowed() && power_sleep_budget_ms() > 0 &&    
      (uint32_t)(millis() - s_idle_enter_ms) > 5000) {    
    s_idle_enter_ms = 0;  
    beacon_set_state(ST_SLEEP);    
  }    
}  
  
static void st_measure() {  
  climate_take_sample();  
  beacon_set_state(ST_IDLE);  
}  
  
static void st_log_flush() {  
  climate_flush();  
  beacon_set_state(ST_IDLE);  
}  
  
static void st_config_update() {  
  // Применение новой конфигурации: парсинг + коммит Flash  
  cfg_parse_set(fm_file_data(FM_SET), fm_file_size(FM_SET), &hw_cfg);  
  cfg_parse_tx(fm_file_data(FM_TX),  fm_file_size(FM_TX),  &tx_cfg);  
  debug_flag = hw_cfg.debug_flag;  
  flash_store_commit();  
  rt.config_pending = false;  
  rt.applied_generation = rt.config_generation;  
  beacon_set_state(ST_IDLE);  
}  
  
static void st_tx_prepare() {    
  if (s_tx_task < 0 || s_tx_task >= MAX_SCHEDULE_TASKS) {  
    // TXTEST без задачи расписания — берём задачу 0 как тестовую  
    s_tx_task = 0;  
  }  
  TaskItem* t = &scheduler_tasks()[s_tx_task];    
  s_mode = mode_jtty();   // пока единственная мода; позже — по t->mode  
  
  // Сетка тонов: база = freq_hz + смещение мода  
  const ModeDesc* md = s_mode->desc();  
  uint64_t base_mHz = (uint64_t)t->freq_hz * 1000ULL + md->base_offset_mHz;  
  
  if (!vfo_prepare_grid(base_mHz, md->step_mHz, md->ntones)) {  
    diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);  
    s_tx_task = -1;  
    beacon_set_state(ST_IDLE);  
    return;  
  }  
  
  // Сообщение грузим ДО поднятия ВЧ — отказ без эфира  
  char msg[80];  
  build_tx_message(msg, sizeof(msg));  
  if (!jtty_load_message(msg)) {  
    s_tx_task = -1;  
    beacon_set_state(ST_IDLE);  
    return;  
  }  
  
  // Поднимаем тракт: AMP → несущая → старт мода  
  if (hw_cfg.pin_amp_act >= 0) digitalWrite(hw_cfg.pin_amp_act, HIGH);  
  if (!vfo_key(true)) {  
    if (hw_cfg.pin_amp_act >= 0) digitalWrite(hw_cfg.pin_amp_act, LOW);  
    s_tx_task = -1;  
    beacon_set_state(ST_IDLE);  
    return;  
  }  
  
  rt.is_transmitting = true;  
  wd_resume(WD_CH_TX);  
  diag_event(EV_TX_START, (uint8_t)s_tx_task);  
  s_mode->start(time_us_64());  
  beacon_set_state(ST_TX_ACTIVE);  
}  
  
static void st_tx_active() {  
  if (!s_mode->service()) {  
    // service вернул false — ошибка VFO → аварийный стоп  
    beacon_request_tx_stop(TX_STOP_VFO_ERROR);  
    return;  
  }  
  wd_report(WD_CH_TX);  
  if (s_mode->is_finished()) {  
    rt.last_tx_stop_reason = TX_STOP_OK;  
    beacon_set_state(ST_TX_STOP);  
  }  
}  
  
static void st_tx_stop() {  
  // Физическая последовательность гашения — только здесь  
  if (hw_cfg.pin_amp_act >= 0) digitalWrite(hw_cfg.pin_amp_act, LOW);  
  vfo_key(false);  
  vfo_dds_release();          // снять boost, если бэкенд DDS  
  rt.is_transmitting = false;  
  wd_suspend(WD_CH_TX);  
  
  if (rt.last_tx_stop_reason == TX_STOP_OK) {  
    diag_event(EV_TX_FINISH, (uint8_t)s_tx_task);  
  } else {  
    diag_event(EV_TX_ABORT, rt.last_tx_stop_reason);  
    diag_count_tx_abort();  
    // Потерянный бэкенд → попытка отката на резервный  
    if (rt.last_tx_stop_reason == TX_STOP_VFO_ERROR) vfo_fallback();  
  }  
  s_tx_task = -1;  
  beacon_set_state(ST_IDLE);  
}  
  
static void st_sleep() {  
  power_enter_sleep();   // блокируется до пробуждения или отказа  
  beacon_set_state(ST_IDLE);  
}  
  
static void st_error_recovery() {  
  // Классифицированное восстановление по rt.last_error_source  
  diag_event(EV_RECOVERY_OK, rt.last_error_source);  
  rt.last_error_source = 0;  
  beacon_set_state(ST_IDLE);  
}  
  
// ============================================================================  
// setup()  
// ============================================================================  

/*

void setup() {  
  diag_init();                    // первой: причина сброса, EV_BOOT  
  Serial.begin(115200);  
  uint32_t t0 = millis();  
  while (!Serial && (millis() - t0) < 2000) {}   // USB-терминал — не обязателен  
  
  beacon_init();  
  power_init();                   // безопасные пины AMP/отсечек  
  core_sync_init();               // до запуска Core 1  
  
  flash_store_init();  
  fm_init();                      // RAM-диск + MSC (диск "не вставлен")  
  
  // Самодиагностика: BASIC или FULL_SCAN при пустой DEVICES.TBL  
  if (board_first_start_pending()) {  
    board_init(BI_FULL_SCAN);  
    board_init(BI_DDS_CAL);       // калибровка разгона → паспорт  
  } else {  
    board_init(BI_BASIC);  
  }  
  
  rtc_dev_init(&Wire);            // шина RTC — из device_DS при необходимости  
  scheduler_init();  
  sensors_init();  
  climate_init();  
  vfo_init();  
  
  // Конфигурация с диска (или дефолты при первом создании)  
  cfg_parse_set(fm_file_data(FM_SET), fm_file_size(FM_SET), &hw_cfg);  
  cfg_parse_tx(fm_file_data(FM_TX),  fm_file_size(FM_TX),  &tx_cfg);  
  debug_flag = hw_cfg.debug_flag;  
  
  fm_set_ready();                 // диск "вставлен" для хоста  
  wd_init(8000);                  // watchdog — последним, всё уже живо  
  diag_event(EV_SELFTEST_OK, 0);  
  beacon_set_state(ST_IDLE);  
}


  
// ============================================================================  
// loop()  
// ============================================================================  
void loop() {  
  wd_report(WD_CH_MAIN_LOOP);  
  core_sync_poll();               // обслуживание запросов парковки от Core 1  
  beacon_process_requests();      // отложенные стоп/ошибки — первым делом  
  fm_update();                    // MSC: применение правок, remount  
  rtc_poll();                     // контроль живости RTC  
  vfo_poll();                     // сервисный тик бэкенда  
  
  switch (rt.state) {  
    case ST_IDLE:           st_idle();           break;  
    case ST_MEASURE:        st_measure();        break;  
    case ST_LOG_FLUSH:      st_log_flush();      break;  
    case ST_CONFIG_UPDATE:  st_config_update();  break;  
    case ST_TX_PREPARE:     st_tx_prepare();     break;  
    case ST_TX_ACTIVE:      st_tx_active();      break;  
    case ST_TX_STOP:        st_tx_stop();        break;  
    case ST_SLEEP:          st_sleep();          break;  
    case ST_ERROR_RECOVERY: st_error_recovery(); break;  
    default:                beacon_set_state(ST_IDLE); break;  
  }  
  
  wd_service();                   // кормим только при прогрессе всех каналов  
}  

*/

void setup() {    
  fm_msc_register();       // MSC-дескрипторы ПЕРВЫМИ — до энумерации хостом  
  Serial.begin(115200);    
  uint32_t t0 = millis();    
  while (!Serial && (millis() - t0) < 2000) { TinyUSBDevice.task(); }  
  serial_cmd_init();    
    
  diag_init();    
  beacon_init();    
  flash_store_init();      // ДО fm_init: скан слотов    
  fm_init();               // читает FOBJ_CONFIG + fm_set_ready() внутри  
    
  cfg_defaults(&hw_cfg, &tx_cfg);    
  cfg_parse_set(fm_file_data(FM_SET), fm_file_size(FM_SET), &hw_cfg);    
  cfg_parse_tx (fm_file_data(FM_TX),  fm_file_size(FM_TX),  &tx_cfg);    
  debug_flag = hw_cfg.debug_flag;  
    
  power_init();    
  led_init();      
      
  core_sync_init();      
  board_init(BI_BASIC);      // поднимает пины и I2C    
  rtc_dev_init(&Wire);       // после board_init — шина уже жива    
}    
      
void loop() {    
  TinyUSBDevice.task();    // обслуживание стека USB — без него нет энумерации  
  core_sync_poll();    
  fm_update();    
  serial_cmd_poll();    
  rtc_poll();    
  led_poll();    
}     


// ============================================================================    
// Core 1 — парковочный протокол для Flash-операций    
// ============================================================================    
void setup1() {}  
void loop1()  { core_sync_core1_poll(); }  