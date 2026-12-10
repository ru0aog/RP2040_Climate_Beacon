#pragma once  
// ============================================================================  
// config_parser.h — парсеры файлов конфигурации и генераторы по умолчанию  
// Спецификация V2.3:  
//  - SET.TXT — железные настройки (теги [ИМЯ]=значение);  
//  - TX.TXT — расписание передач ([CALL], [QTH], [TASK_XX]);  
//  - DEVICES.TBL — таблица устройств (бинарная, пишет board_init);  
//  - README.TXT — инструкция, генерируется при создании диска.  
// ============================================================================  
  
#include <Arduino.h>  
#include "../scheduler.h"   // TaskItem, MAX_SCHEDULE_TASKS  
  
// ----------------------------------------------------------------------------  
// Железные настройки (SET.TXT)  
// ----------------------------------------------------------------------------  
struct HwConfig {  
  // Пины  
  int8_t  pin_freq_out;       // выход ВЧ (DDS)            [PIN_FREQ_OUT]  
  int8_t  pin_amp_act;        // ключ усилителя            [PIN_AMP_ACT]  
  int8_t  pin_pwr_si;         // питание Si5351            [PIN_PWR_SI]  
  int8_t  pin_pwr_ds;         // питание RTC (не отключаем основной!) [PIN_PWR_DS]  
  int8_t  pin_pwr_bm;         // питание датчиков          [PIN_PWR_BM]  
  int8_t  pin_led;            // светодиод                 [PIN_LED]  
  int8_t  subband_pins[4];    // коммутация ФНЧ            [PIN_SUBBAND_1..4]  
  
  // Генератор  
  uint8_t vfo_backend;        // 0=AUTO 1=DDS 2=SI5351     [VFO]  
  uint8_t si5351_clk_out;     // выход Si5351 0..2         [SI5351_CLK_OUT]  
  
  // Сканирование  
  String  scan_exclude;       // пины-исключения I2C-скана [SCAN_EXCLUDE]  
  
  // Система  
  bool    debug_flag;         // отладочный вывод          [DEBUG]  
  bool    led_enable;         // светодиод разрешён        [LED_ENABLE]  
  int32_t xosc_corr_ppb;      // коррекция кварца, ppb     [XOSC_PPB]  
  uint8_t clim_sample_min;    // интервал климат-замера    [CLIM_SAMPLE_MIN]  
  uint8_t log_format;         // формат LOG.TXT: 0=CSV, 1=таблица [LOG_FORMAT]  
  int16_t report_thr_x10;     // порог эпизодов авто-отчёта, x10 °C [REPORT_THR]  
};  
  
// ----------------------------------------------------------------------------  
// Расписание (TX.TXT)  
// ----------------------------------------------------------------------------  
struct TxConfig {  
  String   callsign;          // позывной                  [CALL]  
  String   qth;               // QTH-локатор               [QTH]  
  TaskItem tasks[MAX_SCHEDULE_TASKS];  
};  
  
// ----------------------------------------------------------------------------  
// API  
// ----------------------------------------------------------------------------  
  
// Значения по умолчанию — до чтения SET.TXT  
void cfg_defaults(HwConfig* hw, TxConfig* tx);  
  
// Парсинг содержимого файлов (данные из fm_file_data()).  
// Возвращают true при успехе; при ошибках — частичное применение + Serial.  
bool cfg_parse_set(const uint8_t* data, uint32_t len, HwConfig* hw);  
bool cfg_parse_tx (const uint8_t* data, uint32_t len, TxConfig* tx);  
  
// Генераторы содержимого по умолчанию (для fm_build_default_disk).  
// Пишут в buf, возвращают длину через out_len.  
void fm_default_set_txt   (uint8_t* buf, uint32_t* out_len);  
void fm_default_tx_txt    (uint8_t* buf, uint32_t* out_len);  
void fm_default_readme_txt(uint8_t* buf, uint32_t* out_len);  
void fm_default_devices   (uint8_t* buf, uint32_t* out_len);  
void fm_default_log       (uint8_t* buf, uint32_t* out_len);  
  
// Глобальные экземпляры конфигурации (заполняются в CONFIG_UPDATE)  
extern HwConfig hw_cfg;  
extern TxConfig tx_cfg;  
const uint8_t* fm_readme_data(uint32_t* len);  