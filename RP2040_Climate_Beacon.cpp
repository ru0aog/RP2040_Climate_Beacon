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
#include "src/modes/cw.h"
#include "src/modes/jtty_codec.h"
#include "src/modes/jtty.h"
#include "src/modes/rtty.h"        // rtty_load_message  
#include "src/modes/rsid.h"        // rsid_load_code 
#include "src/storage/flash_store.h"  
#include "src/storage/file_manager.h"  
#include "src/storage/config_parser.h"
#include "src/storage/log_ring.h"      // кольцевой лог LOG.TXT  
#include "src/storage/report_store.h"  // кольцо отчётов RPT_*  
#include "src/trx/core_sync.h"  
#include "src/vfo/vfo_iface.h"    
#include "src/vfo/vfo.h"
#include "src/vfo/vfo_1tone.h"    // vfo_1tone_poll — дизер GPOUT на Core 1
#include "src/vfo/vfo_dds.h"      // vfo_dds_poll — MASH-1-1 на PIO clkdiv, Core 1
#include "hardware/watchdog.h"    // watchdog_hw->scratch — маркер OCTEST    

extern bool report_generate_save(uint32_t t0, uint32_t t1, int16_t thr, bool auto_rpt);    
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
static bool        s_tx_loop = false;     // TXLOOP: кадр перезапускается бесконечно  
  
void txloop_set(bool on) { s_tx_loop = on; }   // вызывается из serial_cmd    
static uint32_t    s_idle_enter_ms = 0;   // метка входа в IDLE (для SLEEP)    
  
// Колбэки TinyUSB: хост подключил/отключил шину.    
// Без них rt.usb_connected всегда false → power_sleep_allowed()    
// разрешает SLEEP при воткнутом кабеле → порт отваливается через 5 с.    
void tud_mount_cb(void)   { rt.usb_connected = true; }    
void tud_umount_cb(void)  { rt.usb_connected = false; }    
void tud_suspend_cb(bool) { rt.usb_connected = false; }  // USB suspend = хост спит    
void tud_resume_cb(void)  { rt.usb_connected = true; }    
  
// ============================================================================  
// Формирование JTTY-отчёта (по образцу RP2040_beacon)  
// ============================================================================  
static void build_tx_message(char* buf, uint8_t buf_size) {    
  char tele[48];    
  SensorData d;    
  sensors_measure(&d);    
  sensors_telemetry(&d, tele, sizeof(tele));    
    
  // Короткий формат: без climate-блока и OVER — иначе сообщение    
  // не влезает в JTTY_MAX_FRAMES*5 и jtty_load_message возвращает false    
  snprintf(buf, buf_size, "DE %s/B %s %s",      
           tx_cfg.callsign.c_str(), tx_cfg.qth.c_str(), tele);      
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
  // 2. Отложенные записи лога (накопились во время TX)      
  log_ring_flush_deferred();      
  // 3. Климатический замер    
  if (climate_sample_due()) {    
    s_idle_enter_ms = 0;  
    beacon_set_state(ST_MEASURE);    
    return;    
  }    
  // 4. Конфигурация с ПК — применить и закоммитить во Flash    
  if (rt.config_pending) {    
    s_idle_enter_ms = 0;    
    beacon_set_state(ST_CONFIG_UPDATE);    
    return;    
  }  
  // 5. Авто-отчёт: раз в сутки после 15:00 UTC, за последние 24 часа.  
  //    Порог — hw_cfg.report_thr_x10 (ключ REPORT_THR в SET.TXT, дефолт 0).  
  //    Без верхней границы окна: если в 15:00 шёл TX — сгенерируется  
  //    при первом же IDLE после 15:00. Защита от повтора — по дате.  
  {  
    static uint32_t s_last_auto_day = 0;  
    uint32_t now = rtc_epoch();  
    uint32_t day = now / 86400UL;  
    uint32_t sod = now % 86400UL;  
    if (sod >= 15UL * 3600 && day != s_last_auto_day) {  
      s_last_auto_day = day;  
      report_generate_save(now - 86400UL, now, hw_cfg.report_thr_x10, true);  
    }  
  }  
  /*
  // 5. Сон — если разрешён, USB отключён и есть бюджет        
  if (!rt.usb_connected && power_sleep_allowed() &&        
      power_sleep_budget_ms() > 0 &&        
      (uint32_t)(millis() - s_idle_enter_ms) > 5000) {      
    s_idle_enter_ms = 0;  
    beacon_set_state(ST_SLEEP);    
  }  
  */  
}  
  
static void st_measure() {  
  climate_take_sample();  
  beacon_set_state(ST_IDLE);  
}  
  
static void st_log_flush() {    
  // no-op: запись в лог выполняет log_ring_append() на каждом замере;    
  // состояние оставлено для совместимости с enum BeaconState    
  beacon_set_state(ST_IDLE);    
}    
  
static void st_config_update() {  
  // Применение новой конфигурации: парсинг + коммит Flash  
  cfg_parse_set(fm_file_data(FM_SET), fm_file_size(FM_SET), &hw_cfg);
  cfg_parse_tx(fm_file_data(FM_TX),  fm_file_size(FM_TX),  &tx_cfg);
  memcpy(scheduler_tasks(), tx_cfg.tasks, sizeof(tx_cfg.tasks));
  debug_flag = hw_cfg.debug_flag;
  if (!flash_store_commit()) {  
    diag_event(EV_FLASH_ERROR, 0xFD);   // коммит не удался — запрос остался в очереди  
  }  
  rt.config_pending = false;  
  rt.applied_generation = rt.config_generation;  
  beacon_set_state(ST_IDLE);  
}  
  
uint32_t g_tx_freq_override = 0;   // 0 = из задачи; >0 = принудительная частота      
uint8_t  g_tx_mode_override = 0xFF; // 0xFF = из задачи; иначе ModeId (RTTYTX/RSIDTX)      
char     g_tx_text[64] = {0};       // текст из RTTYTX <текст>; "" = build_tx_message      
bool     g_rtty_invert = false;     // RTTYTX INV — инверсия mark/space      
uint8_t  g_rsid_code = 39;          // код из RSIDTX <код>; 39 = RTTY-45 по умолчанию       
uint8_t g_cw_wpm = 20;              // скорость CW по умолчанию  

static void st_tx_prepare() {      
  if (s_tx_task < 0 || s_tx_task >= MAX_SCHEDULE_TASKS) {    
    s_tx_task = 0;    
  }    
  TaskItem* t = &scheduler_tasks()[s_tx_task];          
  // Частота — локально, задачу расписания не трогаем:      
  // иначе TXLOOP <freq> навсегда переписывал бы freq_hz задачи      
  uint32_t freq_hz;      
  if (g_tx_freq_override) {      
    freq_hz = g_tx_freq_override;      // частота из TXLOOP/TXTEST <freq_hz>      
  } else if (t->active && t->freq_hz) {      
    freq_hz = t->freq_hz;              // частота задачи расписания      
  } else {      
    freq_hz = 14097000;                // тестовая частота без задачи      
  }      
  // Мода: override из CLI (RTTYTX/RSIDTX) > задача расписания > JTTY    
  uint8_t mode_id = (g_tx_mode_override != 0xFF) ? g_tx_mode_override    
                  : (t->active ? t->mode : MODE_JTTY);    
  s_mode = mode_by_id(mode_id);    
  if (!s_mode) {    
    Serial.printf("[TX] FAIL: unknown mode %u\n", (unsigned)mode_id);    
    diag_event(EV_TX_ABORT, 0xE3);    
    s_tx_task = -1;    
    beacon_set_state(ST_IDLE);    
    return;    
  }    
    
  // Сетка тонов: база = freq_hz + смещение мода        
  const ModeDesc* md = s_mode->desc();        
  uint64_t base_mHz = (uint64_t)freq_hz * 1000ULL + md->base_offset_mHz;      
    
  Serial.printf("[TX] grid: freq=%lu Hz base=%llu mHz step=%llu mHz tones=%u\n",  
                (unsigned long)freq_hz, (unsigned long long)base_mHz,  
                (unsigned long long)md->step_mHz, (unsigned)md->ntones);  
    
  if (!vfo_prepare_grid(base_mHz, md->step_mHz, md->ntones)) {    
    diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);  
    s_tx_task = -1;  
    beacon_set_state(ST_IDLE);  
    return;  
  }  
  
  // Сообщение грузим ДО поднятия ВЧ — отказ без эфира    
  char msg[80];    
  if (g_tx_text[0]) {    
    strncpy(msg, g_tx_text, sizeof(msg) - 1);   // текст из RTTYTX    
    msg[sizeof(msg) - 1] = 0;    
  } else {    
    build_tx_message(msg, sizeof(msg));         // телеметрия по умолчанию    
  }    
  bool load_ok;    
  switch (mode_id) {
    case MODE_CW:   load_ok = cw_load_message(msg, g_cw_wpm); break;
    case MODE_RTTY: load_ok = rtty_load_message(msg, g_rtty_invert); break;
    // Код RSID: из задачи (t->param) или из RSIDTX <код> (g_rsid_code)
    case MODE_RSID: load_ok = rsid_load_code(t->active ? t->param : g_rsid_code); break;
    default:        load_ok = jtty_load_message(msg); break;
  }    
  if (!load_ok) {        
    Serial.printf("[TX] encode FAIL mode=%u len=%u msg='%s'\n",      
                  (unsigned)mode_id, (unsigned)strlen(msg), msg);      
    diag_event(EV_TX_ABORT, 0xE1);        // encode fail — битый позывной/сообщение        
    s_tx_task = -1;        
    beacon_set_state(ST_IDLE);        
    return;        
  }        
    
  // Поднимаем тракт: AMP → несущая → старт мода    
  if (hw_cfg.pin_amp_act >= 0) digitalWrite(hw_cfg.pin_amp_act, HIGH);    
  if (!vfo_key(true)) {    
    diag_event(EV_TX_ABORT, 0xE2);        // vfo_key/start fail    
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
    if (s_tx_loop) {    
      s_mode->start(time_us_64());   // новый кадр сразу, без паузы    
    } else {    
      rt.last_tx_stop_reason = TX_STOP_OK;    
      beacon_set_state(ST_TX_STOP);    
    }    
  }    
}  
  
static void st_tx_stop() {  
  // Физическая последовательность гашения — только здесь  
  if (hw_cfg.pin_amp_act >= 0) digitalWrite(hw_cfg.pin_amp_act, LOW);  
  vfo_key(false);  
  vfo_1tone_release();          // снять boost, если бэкенд clk_gpout    
  vfo_dds_clk_boost_exit();     // снять boost, если бэкенд PIO-DDS (pll_sys -> 133 МГц)    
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
  s_tx_loop = false;                 // одноразовый режим: стоп снимает loop        
  g_tx_freq_override = 0;            // и принудительная частота        
  g_tx_mode_override = 0xFF;         // и мода      
  g_tx_text[0] = 0;                  // и текст      
  g_rtty_invert = false;      
  g_rsid_code = 39;                  // и код RSID — к умолчанию      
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
// Core 0
// ============================================================================  

void setup() {  
  core_sync_init();             // ДО flash_store_init/fm_init: append паркует core1        
  
  // Разгон pll_sys -> 192 МГц и пересадка clk_usb -> pll_sys/4 = 48 МГц    
  // ДО Serial.begin()/TinyUSBDevice: переключение clk_usb на лету вешает    
  // работающий контроллер (проверено — tud_init не поднимает). Здесь стек    
  // ещё не стартовал, USB поднимется сразу на pll_sys и не отвалится никогда.    
  // pll_usb с этого момента свободен для ВЧ-синтеза (DDSRAW).    

  vfo_1tone_enter();
  // vfo_1tone_init_lite(); 
  
  flash_store_init();           // ДО fm_init: скан слотов        
  log_ring_init();              // ДО fm_init: скан кольца → synth_len для каталога  
  report_store_init();          // ДО fm_init: скан кольца отчётов → dir-записи RPT_*  
  fm_init();                    // восстановление файлов + fm_set_ready()      
  fm_msc_register();            // MSC-дескрипторы ПЕРВЫМИ — до энумерации    
  Serial.begin(115200);    
  led_init();  
  led_set(0, 0, 100);  
  
  // Маркер OCTEST: МГц ступени, на которой плата умерла (0 = не было)  
  uint32_t octest_mhz = watchdog_hw->scratch[0];  
  if (octest_mhz) {  
    watchdog_hw->scratch[0] = 0;  
    Serial.printf("[OCTEST] reboot marker: died at %lu MHz step\n",  
                  (unsigned long)octest_mhz);  
  }  
  uint32_t t0 = millis();  
  while (!Serial && (millis() - t0) < 2000) { TinyUSBDevice.task(); }  
  serial_cmd_init();  
  
  diag_init();    
  beacon_init();    
  
  cfg_defaults(&hw_cfg, &tx_cfg);    
  scheduler_init();             // ДО cfg_parse_tx — парсер пишет в scheduler_tasks()    
  cfg_parse_set(fm_file_data(FM_SET), fm_file_size(FM_SET), &hw_cfg);  
  cfg_parse_tx (fm_file_data(FM_TX),  fm_file_size(FM_TX),  &tx_cfg);  
  memcpy(scheduler_tasks(), tx_cfg.tasks, sizeof(tx_cfg.tasks));  // задачи → планировщик    
  debug_flag = hw_cfg.debug_flag;  
    
  power_init();                 // hw_cfg заполнен — пины корректны    
  

  // Самодиагностика: FULL_SCAN при пустой DEVICES.TBL   
  if (board_first_start_pending()) {    
    board_init(BI_FULL_SCAN);    
  } else {    
    board_init(BI_BASIC);    
  }    


  // Автодетект потолка разгона: один раз в жизни платы,    
  // пока паспорт пуст (clk_sys_max_hz == 0). Прогон может    
  // умереть на ступени — после ребута паспорт уже записан,    
  // повторного запуска не будет.    
  {    
    const HwPassport* pp = flash_store_passport();    
    if (!pp || pp->clk_sys_max_hz == 0) {    
      Serial.println(F("[BOOT] Паспорт пуст — автодетект потолка (DDS_CAL)"));    
      Serial.flush();    
      board_init(BI_DDS_CAL);    
    }    
  }    

  //board_init(BI_BASIC);

  rtc_dev_init(&Wire);          // после board_init — шина жива  
  led_set(0, 100, 100);
  sensors_init();  
  led_set(100, 0, 0);
  climate_init();

  vfo_init();                   // после cfg_parse — hw_cfg.vfo_backend известен  

  led_set(0, 100, 0);

  wd_init(8000);                // watchdog — последним, всё уже живо  
  diag_event(EV_SELFTEST_OK, 0);  
  beacon_set_state(ST_IDLE);
  led_set(0, 0, 0);
}  

void loop() {    
  // TX — высший приоритет: символы JTTY 32 мс, просадка loop()    
  // схлопывает символы (рванина). Обслуживаем до тяжёлых веток    
  // и повторно в конце — окно между вызовами минимально.    
  if (rt.state == ST_TX_ACTIVE) st_tx_active();    
    
  TinyUSBDevice.task();         // стек USB — без него нет диска    
  wd_report(WD_CH_MAIN_LOOP);    
  core_sync_poll();    
  beacon_process_requests();    // отложенные стоп/ошибки — первым делом    
  fm_update();    
  serial_cmd_poll();    
  rtc_poll();    
  vfo_poll();    
  led_poll();    
  climate_update();             // подзамеры — без этого st_measure() пуст    
    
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
    
  // Повторное обслуживание TX после тяжёлых веток: если они    
  // съели часть слота — тон выдаётся в этом же цикле, а не в следующем    
  if (rt.state == ST_TX_ACTIVE) st_tx_active();    
    
  wd_service();    
}    

// ============================================================================    
// Core 1 — парковочный протокол для Flash-операций    
// ============================================================================    
void setup1() {}

void loop1()  {        
  core_sync_core1_poll();   // парковка Flash-операций — первой        
  vfo_1tone_poll();           // дизер clk_gpout.div (no-op, если !running)    
  // vfo_dds_poll();             // MASH-1-1 на PIO clkdiv (no-op, если !running)    
  // Если ни один дизер не активен — спим здесь один раз вместо двух.      
  if (!vfo_1tone_running() && !vfo_dds_running()) sleep_ms(1);    
}
