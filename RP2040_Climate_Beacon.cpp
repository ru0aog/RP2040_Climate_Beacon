// ============================================================================
// RP2040_Climate_Beacon.cpp — автономный климатический мультимодовый маяк на RP2040
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040) | Лицензия: AGPL-3.0
// Автор: Станислав, RU0AOG (https://github.com/ru0aog/RP2040_Climate_Beacon)
// ----------------------------------------------------------------------------
// Спецификация:
//  - Конечный автомат состояний на Core 0;
//  - Прямой цифровой синтез ВЧ и внешний синтезатор Si5351; 
//    обслуживание дизера на Core 1 с протоколом безопасной парковки ядра
//    при операциях записи во Flash (core_sync);
//  - 20 видов связи (CW, JTTY, FT8/FT4/JS8, WSPR, AX.25/APRS WX + KISS TNC,
//    SSTV HD, RTTY, Olivia, Contestia, MFSK, THOR, DominoEX, FSQ, IFKP и др.);
//  - Метеотелеметрия (AHT20, BME280/BMP280/BMP180, DS18B20, DS3231), суточная
//    статистика, кольцевой лог и авто-отчёты на виртуальном USB-диске FAT16.
// ============================================================================
  
#include <Arduino.h>
#include <Adafruit_TinyUSB.h>   // TinyUSBDevice, usb_msc  
#include "src/config.h"  
#include "src/diagnostics.h"  
#include "src/beacon_state.h"  
#include "src/watchdog.h"  
#include "src/board_init.h"
#include "src/led.h"
#include "src/power.h" 
#include "src/rtc.h"  
#include "src/scheduler.h"  
#include "src/serial_cmd.h"
#include "src/ui/gui_status.h"   // gui_status_init/poll — телеметрия [ST]
#include "src/disp/disp.h"       // disp_* менеджер + msg_* диспетчер сообщений  
#include "src/modes/mode_iface.h"  
#include "src/modes/cw.h"
#include "src/modes/jtty_codec.h"
#include "src/modes/jtty.h"
#include "src/modes/rtty.h"        // rtty_load_message  
#include "src/modes/rsid.h"        // rsid_load_code 
#include "src/modes/hell.h"        // hell_load_message — Feld Hell
#include "src/modes/whell.h"       // whell_load_message — waterfall text
#include "src/modes/ax25.h"        // ax25_load_message, ax25_prepare_frequencies
#include "src/modes/olivia.h"      // olivia_load_message
#include "src/modes/contestia.h"   // contestia_load_message
#include "src/modes/mfsk16.h"      // mfsk16_load_message
#include "src/modes/thor.h"        // thor_load_message
#include "src/modes/dominoex.h"    // dominoex_load_message
#include "src/modes/fsq.h"         // fsq_load_message
#include "src/modes/ifkp.h"        // ifkp_load_message
#include "src/modes/navtex.h"      // navtex_load_message
#include "src/modes/wspr.h"        // wspr_load_message
#include "src/modes/qrss.h"        // qrss_load_message
#include "src/modes/ft8.h"         // ft8_load_message
#include "src/modes/psk31.h"       // psk31_load_message
#include "src/modes/sstv.h"        // sstv_load_message
#include "src/storage/flash_store.h"  
#include "src/storage/file_manager.h"  
#include "src/storage/config_parser.h"
#include "src/storage/log_ring.h"      // кольцевой лог LOG.TXT  
#include "src/storage/report_store.h"  // хранилище суточных отчётов RPT_*
#include "src/trx/core_sync.h"
#include "src/trx/template.h"     // tx_tpl_expand — шаблон [MSG]
#include "src/trx/tx_seq.h"       // mode_seq + tx_seq_set_ctx — секвенсор этапа 2
#include "src/ui/enc_ui.h"
#include "src/sensors/sensors.h"
#include "src/sensors/climate.h"
#include "src/gps/gps.h"          // NMEA GPS-модуль (NEO-6M/7M/8M) + 1PPS
#include "src/bt/bt_uart.h"       // Bluetooth UART (JDY-33 SPP/BLE)
#include "src/vfo/vfo_iface.h"    
#include "src/vfo/vfo.h"
#include "src/vfo/vfo_dds.h"      // vfo_dds_poll — дизер clk_gpout.div, Core 1
#include "src/vfo/vfo_pdds.h"     // vfo_pdds_poll — MASH-дизер sm.clkdiv, Core 1
#include "src/vfo/si5351_driver.h"// si5351_set_fast_i2c — 1 МГц I2C для SSTV и скоростного AX.25
#include "hardware/watchdog.h"    // watchdog_hw->scratch — маркер OCTEST    
#include "tusb.h"   // tud_disconnect  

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
static int8_t      s_queued_manual_task = -1; // задача ручного пуска поверх текущей TX
static bool        s_tx_loop = false;     // TXLOOP: кадр перезапускается бесконечно  
  
void txloop_set(bool on) { s_tx_loop = on; }   // вызывается из serial_cmd    
static uint32_t    s_idle_enter_ms = 0;   // метка входа в IDLE (для SLEEP)    

// Очередь сырых пакетов AX.25 от KISS TNC (режим SYS_MODE_APRS)
struct KissFrameSlot {
  uint16_t len;
  uint8_t  data[145];
};
static KissFrameSlot s_kiss_q[4];
static uint8_t       s_kiss_head = 0;
static uint8_t       s_kiss_tail = 0;
static uint8_t       s_kiss_cnt  = 0;
static bool          s_kiss_tx_active = false;
static KissFrameSlot s_kiss_cur;

bool kiss_enqueue_frame(const uint8_t* frame, uint16_t len) {
  if (!frame || len < 15u || len > 145u || s_kiss_cnt >= 4u) return false;
  s_kiss_q[s_kiss_head].len = len;
  memcpy(s_kiss_q[s_kiss_head].data, frame, len);
  s_kiss_head = (uint8_t)((s_kiss_head + 1u) & 3u);
  s_kiss_cnt++;
  return true;
}

void kiss_clear_queue(void) {
  s_kiss_head = s_kiss_tail = s_kiss_cnt = 0;
}
  
// Колбэки TinyUSB: хост подключил/отключил шину.    
// Без них rt.usb_connected всегда false → power_sleep_allowed()    
// разрешает SLEEP при воткнутом кабеле → порт отваливается через 5 с.    
void tud_mount_cb(void)   { rt.usb_connected = true; }    
void tud_umount_cb(void)  { rt.usb_connected = false; }    
void tud_suspend_cb(bool) { rt.usb_connected = false; }  // USB suspend = хост спит    
void tud_resume_cb(void)  { rt.usb_connected = true; }    
  
extern uint32_t g_tx_freq_override;
extern uint8_t  g_tx_mode_override;
extern uint32_t g_tx_submode;

// ----------------------------------------------------------------------------
// Генерация и сохранение отчёта в report_store (MM-DD_AA.TXT / MM-DD_NN.TXT)
// ----------------------------------------------------------------------------
static char*    s_rpt_buf = nullptr;
static uint32_t s_rpt_pos = 0;

static void rpt_emit_cb(const char* line) {
  if (!s_rpt_buf || !line) return;
  size_t n = strlen(line);
  if (s_rpt_pos + n >= RPT_TEXT_MAX) {
    n = (RPT_TEXT_MAX > s_rpt_pos + 1) ? (RPT_TEXT_MAX - s_rpt_pos - 1) : 0;
  }
  if (n > 0) {
    memcpy(s_rpt_buf + s_rpt_pos, line, n);
    s_rpt_pos += (uint32_t)n;
    s_rpt_buf[s_rpt_pos] = 0;
  }
}

bool report_generate_save(uint32_t t0, uint32_t t1, int16_t thr_x10, bool auto_rpt) {
  static char rpt_work[RPT_TEXT_MAX];
  s_rpt_buf = rpt_work;
  s_rpt_pos = 0;
  rpt_work[0] = 0;

  log_ring_report(t0, t1, thr_x10, rpt_emit_cb);
  s_rpt_buf = nullptr;
  if (s_rpt_pos == 0) return false;

  uint16_t y = 2026; uint8_t mo = 1, d = 1, h = 0, mi = 0, se = 0, wd = 1;
  uint32_t ref_ep = (t1 != UINT32_MAX && t1 > 0) ? t1 : rtc_epoch();
  char dt[12], tm[10];
  log_ring_epoch_to_dt(ref_ep, dt, tm);
  if (strlen(dt) >= 10 && dt[0] != 'N') {
    mo = (uint8_t)atoi(dt + 5);
    d  = (uint8_t)atoi(dt + 8);
  } else {
    rtc_get_datetime(&y, &mo, &d, &h, &mi, &se, &wd);
  }

  char name83[13];
  snprintf(name83, sizeof(name83), "%02u-%02u_%s.TXT",
           (unsigned)mo, (unsigned)d, auto_rpt ? "AA" : "NN");
  bool ok = report_store_append(name83, (const uint8_t*)rpt_work, s_rpt_pos);
  if (ok) {
    fm_refresh_reports();
    report_store_clear_dirty();
  }
  return ok;
}

static uint32_t s_last_auto_rpt_day = 0;

static void check_daily_auto_report(void) {
  if (rt.is_transmitting || log_ring_count() == 0) return;
  uint16_t y; uint8_t mo, d, h, mi, se, wd;
  if (!rtc_get_datetime(&y, &mo, &d, &h, &mi, &se, &wd)) return;
  uint32_t ep = rtc_epoch();
  if (ep < 1704067200UL) return;
  uint32_t day_id = ep / 86400UL;
  // Ежедневный суточный отчёт в 15:00 UTC (22:00 местн. для UTC+7)
  if (h == 15 && mi == 0 && s_last_auto_rpt_day != day_id) {
    s_last_auto_rpt_day = day_id;
    uint32_t t1 = ep;
    uint32_t t0 = (t1 > 86400UL) ? (t1 - 86400UL) : 0;
    if (report_generate_save(t0, t1, hw_cfg.report_thr_x10, true)) {
      Serial.println(F("[RPT] суточный авто-отчёт сформирован и сохранён"));
    }
  }
}

// ============================================================================  
// Обработчики состояний  
// ============================================================================  
static void st_idle() {
  if (s_idle_enter_ms == 0) s_idle_enter_ms = millis();  // метка входа в IDLE    
  // 0. Запись файла с ПК в полёте или конфиг ждёт применения —    
  //    TX не стартуем: иначе прерванная записью посылка перезапустится    
  //    со СТАРЫМИ параметрами до того, как fm_update допарсит файл.    
  //    Дебаунс ~1 с, затем ST_CONFIG_UPDATE применит конфиг —    
  //    и только после этого задача пойдёт с новыми параметрами.    
  if (!fm_save_inflight() && !rt.config_pending) {    
    // 0.5. Очередь пакетов KISS TNC (в режиме АПРС)
    if (sysmode_aprs_mode() && s_kiss_cnt > 0 && !rt.is_transmitting) {
      s_kiss_cur = s_kiss_q[s_kiss_tail];
      s_kiss_tail = (uint8_t)((s_kiss_tail + 1u) & 3u);
      s_kiss_cnt--;
      s_kiss_tx_active = true;
      g_tx_mode_override = MODE_AX25;
      g_tx_freq_override = hw_cfg.aprs_freq_hz ? hw_cfg.aprs_freq_hz : 144800000UL;
      g_tx_submode = hw_cfg.aprs_baud ? hw_cfg.aprs_baud : 1200u;
      s_tx_task = -1;
      s_idle_enter_ms = 0;
      beacon_set_state(ST_TX_PREPARE);
      return;
    }
    // 1. Расписание — высший приоритет      
    int8_t task = scheduler_check();      
 
    if (task >= 0) {      
      s_tx_task = task;      
      s_idle_enter_ms = 0;    
      beacon_set_state(ST_TX_PREPARE);      
      return;      
    }      
  }
  // 2. Отложенные записи лога (накопились во время TX)      
  log_ring_flush_deferred();      
  // 3. Ежедневный суточный авто-отчёт (15:00 UTC)
  check_daily_auto_report();

  // 4. Конфигурация с ПК — применить и закоммитить во Flash.  
  //    flash_store_write отклоняет записи в первые 5 с после boot  
  //    (EV_FLASH_ERROR 0xFF) — не входим в CONFIG_UPDATE раньше  
  //    разрешённого окна: pending сохранится и применится позже.  
  if ((rt.config_pending || flash_store_pending()) && millis() >= 5000) {        
    s_idle_enter_ms = 0;        
    beacon_set_state(ST_CONFIG_UPDATE);        
    return;        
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
  sensors_measure_now();
  beacon_set_state(ST_IDLE);  
}  
  
static void st_log_flush() {    
  // no-op: запись в лог выполняет log_ring_append() на каждом замере;    
  // состояние оставлено для совместимости с enum BeaconState    
  beacon_set_state(ST_IDLE);    
}    
  
static void st_config_update() {      
  // Применение новой конфигурации: парсинг + коммит Flash      
  cfg_defaults(&hw_cfg, &tx_cfg);   // ДО парсинга: удалённые теги = дефолт, не stale  
  cfg_parse_set(fm_file_data(FM_SET), fm_file_size(FM_SET), &hw_cfg);    
  cfg_parse_tx(fm_file_data(FM_TX),  fm_file_size(FM_TX),  &tx_cfg);
  memcpy(scheduler_tasks(), tx_cfg.tasks, sizeof(tx_cfg.tasks));  

  debug_flag = hw_cfg.debug_flag;
  led_tx_init(hw_cfg.pin_led, hw_cfg.led_invert); // [PIN_LED] и [LED_INV] без ребута
  led_init(hw_cfg.pin_rgb);                       // [PIN_RGB] применяется без ребута  
  power_init();                                   // ключи питания, УМ и ФНЧ без ребута
  sensors_init();                                 // переинициализация 1-Wire/DS18B20 без ребута
  gps_init();                                     // переинициализация GPS UART/PPS/питания без ребута
  bt_uart_init();                                 // переинициализация Bluetooth UART (JDY-33) без ребута
  enc_ui_init();                          // пины энкодера A/B/BTN — без ребута
  vfo_set_reverse(hw_cfg.vfo_reverse);    // [REVERSE] применяется без ребута
  if (!flash_store_commit()) {  
    diag_event(EV_FLASH_ERROR, 0xFD);   // коммит не удался — pending остаётся,
    return;                             // повторная попытка на следующем IDLE
  }
  rt.config_pending = false;
  rt.applied_generation = rt.config_generation;
  
  // Смена класса PIN_FREQ_OUT = смена DDS-топологии. Топология фиксируется    
  // в setup() до старта USB и на лету не перестраивается — только ребут.    
  // Сравниваем с active_topology, а не со старым hw_cfg: он уже перезаписан    
  // парсером выше. Ребут только ПОСЛЕ успешного коммита — иначе новый пин    
  // не переживёт перезагрузку и плата зациклится.    
  DdsTopology new_topo =    
      (hw_cfg.pin_freq_out < 0)                              ? DDS_TOPO_NONE :    
      vfo_dds_pin_valid((uint8_t)hw_cfg.pin_freq_out)        ? DDS_TOPO_GPOUT :    
                                                               DDS_TOPO_PIO;    
  if (new_topo != active_topology) {    
    msg_printf("[CFG] PIN_FREQ_OUT=%d: смена движка DDS, перезагрузка\n",    
               (int)hw_cfg.pin_freq_out);    
    rtc_save_epoch();           // epoch внутреннего RTC -> паспорт (запрос)  
    flash_store_commit();       // дожать запись ДО ребута — иначе epoch потеряется
    Serial.flush();             // дать CDC донести сообщение до хоста
    tud_disconnect();   // штатный detach — хост сразу видит отвал
    delay(500);                 // и USB-диску завершить ответ хосту
    watchdog_reboot(0, 0, 0);   // не возвращается
  }

  beacon_set_state(ST_IDLE);    
}    
  
uint32_t g_tx_freq_override = 0;    // 0 = из задачи; >0 = принудительная частота
uint8_t  g_tx_mode_override = 0xFF; // 0xFF = из задачи; иначе ModeId (RTTYTX/RSIDTX)
char     g_tx_text[1024] = {0};     // текст из RTTYTX <текст>; "" = build_tx_message
bool     g_rtty_invert = false;     // RTTYTX INV — инверсия mark/space  
uint16_t g_rtty_baud_x100 = 0;      // RTTYTX baud x100; 0 = из задачи/дефолт 45.45  
int16_t  g_rtty_shift_hz  = 0;      // RTTYTX разнос, Гц; <0 = INV; 0 = дефолт 170  
uint16_t g_rsid_code = 39;          // код из RSIDTX/GTX <код>; 39 = RTTY-45 по умолчанию
uint8_t  g_cw_wpm = 20;             // скорость CW по умолчанию  
uint8_t  g_tx_wpm_override = 0;     // WPM из CWTX/GTX — одноразовый, сброс в st_tx_stop  
uint32_t g_tx_submode = 0;          // подрежим моды из GTX (одноразовый, сброс в st_tx_stop)
uint32_t g_tx_seq = 0;              // счётчик успешных TX — макрос {SEQ}  

static void st_tx_prepare() {        
  if (!beacon_tx_acquire(TX_OWNER_SCHED)) {   // тракт занят ключом — отказ  
    Serial.println(F("[TX] тракт занят внешним ключом"));  
    s_tx_task = -1;  
    beacon_set_state(ST_IDLE);  
    return;  
  }  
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
  
  // WPM: одноразовый override из CWTX/GTX > param задачи > g_cw_wpm.  
  // Ручная посылка больше НЕ переписывает g_cw_wpm — расписание  
  // не наследует скорость ручной передачи.  
  uint8_t eff_wpm = g_tx_wpm_override ? g_tx_wpm_override  
                  : ((t->active && t->param) ? (uint8_t)t->param : g_cw_wpm);    
  if (!s_mode) {  
    msg_printf("[TX] FAIL: unknown mode %u\n", (unsigned)mode_id);      
    diag_event(EV_TX_ABORT, 0xE3);      
    s_tx_task = -1;      
    beacon_tx_release(TX_OWNER_SCHED);   // отказ до поднятия ВЧ — тракт свободен  
    beacon_set_state(ST_IDLE);      
    return;      
  }      

  // RTTY и подрежимы цифровых мод ДО desc(): меняют step_mHz, ntones, symbol_us и base_offset.
  {
    bool manual = (g_tx_mode_override != 0xFF);
    uint32_t sub = manual ? g_tx_submode : (t->active ? (uint32_t)t->param : 0);
    if (mode_id == MODE_RTTY || mode_id == MODE_SEQ) {
      rtty_set_params(manual ? g_rtty_baud_x100
                             : (t->active ? t->rtty_baud_x100 : 0),
                      manual ? g_rtty_shift_hz
                             : (t->active ? t->rtty_shift_hz  : 0));
    }
    if      (mode_id == MODE_FSQ)       fsq_set_submode(sub);
    else if (mode_id == MODE_IFKP)      ifkp_set_submode(sub);
    else if (mode_id == MODE_THOR)      thor_set_submode(sub);
    else if (mode_id == MODE_DOMINOEX)  dominoex_set_submode(sub);
    else if (mode_id == MODE_OLIVIA)    olivia_set_submode(sub);
    else if (mode_id == MODE_CONTESTIA) contestia_set_submode(sub);
    else if (mode_id == MODE_MFSK16)    mfsk16_set_submode(sub);
    else if (mode_id == MODE_AX25)      ax25_set_submode(sub);
    else if (mode_id == MODE_QRSS)      qrss_set_submode(sub);
    else if (mode_id == MODE_FT8)       ft8_set_submode(sub);
    else if (mode_id == MODE_PSK31)     psk31_set_submode(sub);
    else if (mode_id == MODE_SSTV)      sstv_set_submode(sub);
    else if (mode_id == MODE_WHELL)     whell_set_submode(sub);
  }

  // Сетка тонов: база = freq_hz + смещение мода        
  const ModeDesc* md = s_mode->desc();        
  uint64_t base_mHz = (uint64_t)freq_hz * 1000ULL + md->base_offset_mHz;      
    
  msg_printf("[TX] grid: freq=%lu Hz base=%llu mHz step=%llu mHz tones=%u\n",  
                (unsigned long)freq_hz, (unsigned long long)base_mHz,  
                (unsigned long long)md->step_mHz, (unsigned)md->ntones);  
    
  // AX.25: сетка из 2 тонов с разносом 200 Гц вокруг центральной частоты
  // (mark = freq-100, space = freq+100). vfo_prepare_grid с md->step_mHz
  // поставил бы тон 0 на freq, а не на mark — используем ax25_prepare_frequencies().
  pdds_cw_mode = (mode_id == MODE_CW);
  dds_cw_mode  = pdds_cw_mode;

  bool grid_ok;
  bool allow_snap = (mode_id != MODE_RSID && mode_id != MODE_FT8 &&
                     mode_id != MODE_WSPR && mode_id != MODE_PSK31);
  if (mode_id == MODE_AX25) {
    ax25_prepare_frequencies(freq_hz, hw_cfg.ax25_invert);
    grid_ok = true;   // ax25_prepare_frequencies возвращает void
  } else {
    grid_ok = vfo_prepare_grid(base_mHz, md->step_mHz, md->ntones, allow_snap);
  }
  if (!grid_ok) {
    pdds_cw_mode = false;
    diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);      
    s_tx_task = -1;      
    beacon_tx_release(TX_OWNER_SCHED);
    beacon_set_state(ST_IDLE);      
    return;      
  }      
  // Узкополосный режим для MFSK-мод: дизер выключен (чистый тон)
  vfo_set_narrowband(md->narrowband);
  
  // Сообщение грузим ДО поднятия ВЧ — отказ без эфира.  
  // Источник текста: g_tx_text (RTTYTX/CWTX) или шаблон [MSG] из TX.TXT.  
  // Макросы раскрываются в обоих случаях — единая точка tx_tpl_expand.  
  char msg[1024];  
  msg[0] = 0;
  static char task_tpl[512];
  if (mode_id != MODE_RSID && !s_kiss_tx_active) {  
    const char* tpl = nullptr;
    if (g_tx_text[0]) {
      tpl = g_tx_text;
    } else if (t->active && t->msg_len > 0 &&
               (uint32_t)t->msg_offset + t->msg_len <= fm_file_size(FM_TX)) {
      uint16_t n = (t->msg_len < sizeof(task_tpl) - 1) ? t->msg_len : (sizeof(task_tpl) - 1);
      memcpy(task_tpl, fm_file_data(FM_TX) + t->msg_offset, n);
      task_tpl[n] = 0;
      tpl = task_tpl;
    } else {
      tpl = tx_cfg.msg_template.c_str();
    }

    if (!tpl[0]) tpl = "DE {CALL}/B {LOC}";   // страховка: пустой [MSG]  

    uint8_t wpm = (mode_id == MODE_CW) ? eff_wpm : 0;  
    TxTplCtx ctx;  
    ctx.freq_hz = freq_hz;   // уже вычислен выше: override → задача → 14097000
    ctx.mode_id = mode_id;   // уже вычислен выше с учётом g_tx_mode_override
    ctx.wpm     = wpm;  
    uint16_t need = tx_tpl_expand(tpl, msg, sizeof(msg), &ctx);
    if (need >= sizeof(msg)) {    
      msg_printf("[TX] template overflow: need=%u buf=%u tpl='%s'\n",    
                 (unsigned)need, (unsigned)sizeof(msg), tpl);    
      diag_event(EV_TX_ABORT, 0xE4);      // шаблон не влез — отказ без эфира    
      s_tx_task = -1;    
      beacon_tx_release(TX_OWNER_SCHED);    
      beacon_set_state(ST_IDLE);    
      return;    
    }    
  }  
  // Контекст телеметрии/секвенсора — всегда, не только при макросах:  
  // gui_status читает freq/mode отсюда, иначе [ST] показывает mode=CW freq=0.  
  bool manual = (g_tx_mode_override != 0xFF);   // как в rtty_set_params выше  
  uint32_t sub = manual ? g_tx_submode : (t->active ? (uint32_t)t->param : 0);
  tx_seq_set_ctx(freq_hz,      
                 eff_wpm,               // wpm для CW и CW-сегментов секвенсора  
                 g_rsid_code,           // RSID по умолчанию — из конфига    
                 mode_id,               // мода текстовых сегментов    
                 manual ? g_rtty_baud_x100    
                        : (t->active ? t->rtty_baud_x100 : 0),  // RTTY baud x100    
                 manual ? g_rtty_shift_hz    
                        : (t->active ? t->rtty_shift_hz  : 0),  // RTTY shift, <0=inv    
                 sub);
  
  bool load_ok;    
  if (mode_id != MODE_RSID && tx_seq_present(msg)) {
    // Секвенсор этапа 2: в тексте есть {RSID}/{CAR=s}/{PAUSE=s}/{REP=n}.    
    // Мода текстовых сегментов = мода задачи (mode_id), param свободен.    
    s_mode = mode_seq();    
    load_ok = s_mode->encode(msg, nullptr, 0) > 0;    
  } else {    
    switch (mode_id) {  
      case MODE_CW:   load_ok = cw_load_message(msg, eff_wpm);    
                      break;  
      case MODE_RTTY: load_ok = rtty_load_message(msg,  
                          g_rtty_invert || rtty_is_inverted()); break;
      // Код RSID: из задачи (t->param) или из RSIDTX <код> (g_rsid_code)  
      case MODE_RSID:
          rsid_set_freq(freq_hz);   // ← добавить: парковка/второй бёрст на частоте задачи
          load_ok = rsid_load_code(
              manual ? g_rsid_code : (t->active ? t->param : g_rsid_code));
          break;
      case MODE_HELL: load_ok = hell_load_message(msg); break;
      case MODE_WHELL: load_ok = whell_load_message(msg); break;
      case MODE_AX25:
        if (s_kiss_tx_active) {
          load_ok = ax25_load_raw_frame(s_kiss_cur.data, s_kiss_cur.len);
          s_kiss_tx_active = false;
        } else {
          load_ok = ax25_load_message(msg);
        }
        break;
      case MODE_OLIVIA:    load_ok = olivia_load_message(msg); break;
      case MODE_CONTESTIA: load_ok = contestia_load_message(msg); break;
      case MODE_MFSK16:    load_ok = mfsk16_load_message(msg); break;
      case MODE_THOR:      load_ok = thor_load_message(msg); break;
      case MODE_DOMINOEX:  load_ok = dominoex_load_message(msg); break;
      case MODE_FSQ:       load_ok = fsq_load_message(msg); break;
      case MODE_IFKP:      load_ok = ifkp_load_message(msg); break;
      case MODE_NAVTEX:    load_ok = navtex_load_message(msg); break;
      case MODE_WSPR: {
        uint8_t pwr = (uint8_t)(sub ? sub : 20);
        load_ok = wspr_load_message(nullptr, nullptr, pwr, !manual);
        break;
      }
      case MODE_QRSS:      load_ok = qrss_load_message(msg); break;
      case MODE_FT8: {
        // Для FT8/FT4 из расписания без своего текста ('|') шлём стандартный "CQ <CALL> <GRID4>"
        bool use_std_cq = (!manual && sub != 10u && (!t->active || t->msg_len == 0));
        load_ok = ft8_load_message(use_std_cq ? "" : msg, !manual);
        break;
      }
      case MODE_PSK31:     load_ok = psk31_load_message(msg); break;
      case MODE_SSTV:      load_ok = sstv_load_message(msg); break;
      case MODE_JTTY:  
      default:             load_ok = jtty_load_message(msg); break;  

    }  
  }
  if (!load_ok) {  
    msg_printf("[TX] encode FAIL mode=%u len=%u msg='%s'\n",  
                  (unsigned)mode_id, (unsigned)strlen(msg), msg);  
    diag_event(EV_TX_ABORT, 0xE1);        // encode fail — битый позывной/сообщение  
    s_tx_task = -1;  
    beacon_tx_release(TX_OWNER_SCHED);  
    beacon_set_state(ST_IDLE);  
    return;  
  }  
  wd_report(WD_CH_MAIN_LOOP);
  wd_service();

  // Обновляем строку состояния дисплея ДО поднятия несущей (для потоковых мод)
  rt.is_transmitting = true;
  disp_poll();

  // Поднимаем тракт: ФНЧ поддиапазона -> питание Si5351 -> УМ
  power_set_subband(freq_hz);
  if (vfo_active_backend() == VFO_BACKEND_SI5351) power_set_si(true);
  delay(5); // пауза на срабатывание реле ФНЧ до подачи ВЧ
  power_set_amp(true);

  rt.is_transmitting = true;
  wd_resume(WD_CH_TX);
  diag_event(EV_TX_START, (uint8_t)s_tx_task);

  bool is_ook_start = (mode_id == MODE_CW || mode_id == MODE_QRSS || s_mode == mode_seq());
  if (!is_ook_start) {
    if (!vfo_key(true)) {
      diag_event(EV_TX_ABORT, 0xE2);
      power_set_amp(false);
      power_subband_off();
      rt.is_transmitting = false;
      s_tx_task = -1;
      beacon_tx_release(TX_OWNER_SCHED);
      beacon_set_state(ST_IDLE);
      return;
    }
    led_tx(true);
  }
  if (vfo_active_backend() == VFO_BACKEND_SI5351 && (mode_id == MODE_SSTV || mode_id == MODE_AX25)) {
    si5351_set_fast_i2c(true);
  }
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
  power_set_amp(false);
  vfo_key(false);
  if (vfo_active_backend() == VFO_BACKEND_SI5351) si5351_set_fast_i2c(false);
  power_subband_off();        // обесточить реле ФНЧ в режиме ожидания IDLE
  if (vfo_active_backend() == VFO_BACKEND_DDS) power_set_si(false);

  led_tx(false);              // TX-индикатор в тишину — единая точка гашения
  pdds_cw_mode = false;
  dds_cw_mode  = false;

  vfo_set_narrowband(false);  // вернуть штатный дизер
  vfo_dds_release();          // gpout off + running=false (no-op, если DDS не бежал)
  vfo_pdds_release();         // SM off + running=false (no-op, если PIO-DDS не бежал)
  vfo_pdds_clk_boost_exit();  // pll_sys -> 133 МГц, vsel -> default 
  rt.is_transmitting = false;    
  wd_suspend(WD_CH_TX);    
  log_ring_flush_deferred();   // сбросить очередь TX-событий ДО записи FINISH —  
                             // иначе TX_START уйдёт в кольцо позже TX_FINISH  
    
  uint8_t reason = rt.last_tx_stop_reason;  
  if (reason == TX_STOP_OK) {  
    diag_event(EV_TX_FINISH, (uint8_t)s_tx_task);  
    g_tx_seq++;                     // {SEQ} — только успешные передачи  
  } else {  
    diag_event(EV_TX_ABORT, reason);  
    diag_count_tx_abort();  
    // Потерянный бэкенд → попытка отката на резервный  
    if (reason == TX_STOP_VFO_ERROR) vfo_fallback();  
  }  
  
  // Отметка конца TX — точка отсчёта паузы для S-задач (interval_sec).  
  // Ставим при штатном финише И при остановке оператором/конце окна:  
  // TXSTOP = «задача выполнена», следующая взводится по расписанию,  
  // а не перезапускается немедленно. При сбоях (VFO/I2C/CONFIG) отметка  
  // не ставится — сохраняется retry-семантика «повтор после сбоя».  
  if (reason == TX_STOP_OK || reason == TX_STOP_CMD ||    
      reason == TX_STOP_SCHED_END) {    
    uint16_t y; uint8_t mo, d, h, mi, sec, wd;  
    if (rtc_get_datetime(&y, &mo, &d, &h, &mi, &sec, &wd)) {  
      scheduler_note_tx_end((uint32_t)h * 3600UL +  
                            (uint32_t)mi * 60UL + sec);  
    }  
  }  
  // Взводим следующую NEXT-задачу цепочки только при штатном завершении TX_STOP_OK
  // и только если это была задача расписания (g_tx_mode_override == 0xFF)
  scheduler_note_tx_done((g_tx_mode_override == 0xFF) ? s_tx_task : -1,
                         reason == TX_STOP_OK);
  s_tx_task = -1;        

  s_tx_loop = false;                 // одноразовый режим: стоп снимает loop        
  g_tx_freq_override = 0;            // и принудительная частота          
  g_tx_mode_override = 0xFF;         // и мода        
  g_tx_wpm_override = 0;             // и WPM из CWTX/GTX — одноразовый  
  g_tx_submode = 0;                  // и подрежим из GTX — одноразовый
  g_tx_text[0] = 0;                  // и текст      
  g_rtty_invert = false;        
  g_rsid_code = 39;                  // и код RSID — к умолчанию        
  beacon_tx_release(TX_OWNER_SCHED); // тракт свободен — ключ может работать  
  if (s_queued_manual_task >= 0 && s_queued_manual_task < MAX_SCHEDULE_TASKS) {
    s_tx_task = s_queued_manual_task;
    s_queued_manual_task = -1;
    g_tx_mode_override = 0xFF;
    g_tx_freq_override = 0;
    s_idle_enter_ms = 0;
    beacon_set_state(ST_TX_PREPARE);
    return;
  }
  beacon_set_state(ST_IDLE);      
}    
  
static void st_sleep() {  
  bt_uart_sleep(true);   // перевести JDY-33 в сон AT+SLEEP
  power_enter_sleep();   // блокируется до пробуждения или отказа  
  bt_uart_sleep(false);  // разбудить JDY-33 при выходе из сна
  beacon_set_state(ST_IDLE);  
}  
  
static void st_error_recovery() {  
  // Классифицированное восстановление по rt.last_error_source  
  diag_event(EV_RECOVERY_OK, rt.last_error_source);  
  rt.last_error_source = 0;  
  beacon_set_state(ST_IDLE);  
}  

void beacon_manual_run_task(uint8_t idx) {
  if (idx >= MAX_SCHEDULE_TASKS) return;
  if (rt.is_transmitting) {
    // Если сейчас идёт другая передача — прерываем её и ставим новую в очередь
    s_queued_manual_task = (int8_t)idx;
    beacon_request_tx_stop(TX_STOP_CMD);
    return;
  }
  s_tx_task = (int8_t)idx;
  g_tx_mode_override = 0xFF;
  g_tx_freq_override = 0;
  s_idle_enter_ms = 0;
  beacon_set_state(ST_TX_PREPARE);
}

// ============================================================================  
// Core 0
// ============================================================================  

void setup() {    
  core_sync_init();             // ДО flash_store_init/fm_init: append паркует core1          
    
  flash_store_init();           // ДО fm_init: скан слотов          
  log_ring_init();              // ДО fm_init: скан кольца → synth_len для каталога    
  report_store_init();          // ДО fm_init: скан отчётов → каталог FAT16
  fm_init();                    // восстановление файлов + fm_set_ready()        
    
  // Ранняя конфигурация: PIN_FREQ_OUT определяет клоковую топологию,      
  // а пересадка clk_usb возможна только ДО старта USB-стека (на лету      
  // вешает контроллер — проверено, tud_init не поднимает). Warning'и      
  // парсера здесь уходят в никуда — полный cfg_parse_set повторится      
  // ниже после Serial.begin и отпечатает их снова.      
  cfg_defaults(&hw_cfg, &tx_cfg);      
  cfg_parse_set(fm_file_data(FM_SET), fm_file_size(FM_SET), &hw_cfg);    
    
  // Выбор DDS-топологии — один раз за загрузку, далее read-only:      
  //   GPOUT-пин (21/23/24/25) -> pll_sys=192, pll_usb — RF-синтезатор;      
  //   иной GPIO               -> PIO-DDS: дефолтные клоки RP2040 это уже      
  //                              «pll_usb=48 -> периферия», pll_sys      
  //                              свободен для автотюна (движок — Этап 2);      
  //   -1                      -> DDS off, только Si5351, клоки дефолтные.    
  bool dds_enter_ok = true;
  if (hw_cfg.pin_freq_out < 0) {
    active_topology = DDS_TOPO_NONE;
  } else if (vfo_dds_pin_valid((uint8_t)hw_cfg.pin_freq_out)) {
    active_topology = DDS_TOPO_GPOUT;
    dds_enter_ok = vfo_dds_enter();   // pll_sys->192, clk_usb->pll_sys/4
  } else {
    active_topology = DDS_TOPO_PIO;   // pll_usb=48 -> периферия, pll_sys — автотюн
    dds_enter_ok = vfo_pdds_enter();  // clk_peri -> pll_usb (до TinyUSB!)
  }
    
  fm_msc_register();            // MSC-дескрипторы ПЕРВЫМИ — до энумерации      
  Serial.begin(115200);
  led_init(hw_cfg.pin_rgb);  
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
  gui_status_init();            // телеметрия [ST] выключена до STMON 1
    
  Serial.printf("[BOOT] DDS topology: %s (PIN_FREQ_OUT=%d)\n",    
                active_topology == DDS_TOPO_GPOUT ? "GPOUT (pll_sys=192, pll_usb=RF)" :    
                active_topology == DDS_TOPO_PIO   ? "PIO (pll_usb=48, pll_sys=autotune)" :    
                                                    "NONE (Si5351 only)",    
                (int)hw_cfg.pin_freq_out);    
  if (!dds_enter_ok) Serial.println(F("[BOOT] vfo_dds_enter failed")); 
  
  diag_init();    
  beacon_init();    
  
  cfg_defaults(&hw_cfg, &tx_cfg);    
  scheduler_init();             // ДО cfg_parse_tx — парсер пишет в scheduler_tasks()    
  cfg_parse_set(fm_file_data(FM_SET), fm_file_size(FM_SET), &hw_cfg);  
  cfg_parse_tx (fm_file_data(FM_TX),  fm_file_size(FM_TX),  &tx_cfg);  
  memcpy(scheduler_tasks(), tx_cfg.tasks, sizeof(tx_cfg.tasks));  // задачи → планировщик    
  debug_flag = hw_cfg.debug_flag;  
  led_init(hw_cfg.pin_rgb);               // [PIN_RGB] — адресный RGB WS2812B 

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

  disp_init();                  // после board_init — device_DL заполнен  

  power_init();                 // после board_init/disp_init — занятые пины шин уже известны и защищены
  power_set_ds(true);           // подать питание на DS3231 (если [PIN_PWR_DS] >= 0)
  rtc_dev_init(&Wire);          // после board_init — шина жива  
  sensors_init();               // после rtc_dev_init — опрос датчиков климата (AHT20/BME/DS18B20)
  climate_init();               // после sensors_init — накопитель подзамеров и статистики
  gps_init();                   // запуск NMEA GPS (UART RX + 1PPS + ключ питания)
  bt_uart_init();               // запуск Bluetooth UART (JDY-33 SPP/BLE)
  led_set(0, 100, 100);

  vfo_init();                   // после cfg_parse — hw_cfg.vfo_backend известен    
  vfo_set_reverse(hw_cfg.vfo_reverse); // применить [REVERSE] из SET.TXT при старте
  enc_ui_init();                // валкодер и кнопка меню (A/B/BTN из SET.TXT)
  led_tx_init(hw_cfg.pin_led, hw_cfg.led_invert); // [PIN_LED] и [LED_INV]

  led_set(0, 100, 0);

  /*
  if (TinyUSBDevice.mounted()) {
    TinyUSBDevice.detach();
    delay(150);
    TinyUSBDevice.attach();
  }
  */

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
  
  bool fast_tx = (rt.state == ST_TX_ACTIVE && (s_mode == mode_sstv() || s_mode == mode_psk31() || s_mode == mode_mfsk16() || s_mode == mode_thor() || s_mode == mode_ax25() || s_mode == mode_seq())) || fm_pic_busy();

  // gui_status_poll() — только для медленных мод и не во время TX
  if (rt.state != ST_TX_ACTIVE || !fast_tx) {
    gui_status_poll();
  }

  vfo_poll();

  enc_ui_poll();    // быстрый опрос кнопки и валкодера (< 2 мкс) — СТОП работает в любой моде!
  if (!fast_tx) {
    disp_poll();    // обновление OLED (400 кГц I2C, 1 страница ~3.5 мс)
  }

  // Во время быстрых мод или USB-записи картинки пропускаем фоновые опросы
  if (!fast_tx) {
    rtc_poll();
    sensors_poll();   // фоновый неблокирующий опрос датчиков климата
    climate_update(); // подзамеры климата (10x на интервал) и запись в LOG.TXT
    gps_poll();       // разбор NMEA и контроль питания GPS
    led_poll();
  }
  
  switch (rt.state) {    
    case ST_IDLE:           if (!rt.is_transmitting) st_idle();  break;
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
  uint8_t sync_div = 0;
  while (vfo_pdds_running()) {
    vfo_pdds_poll();
    if ((++sync_div & 0xFFu) == 0u) core_sync_core1_poll();
  }
  while (vfo_dds_running()) {
    vfo_dds_poll();
    if ((++sync_div & 0xFFu) == 0u) core_sync_core1_poll();
  }
  vfo_pdds_poll();          // обработка смены тона при key_up
  if (!vfo_dds_running() && !vfo_pdds_running()) sleep_ms(1);
}

