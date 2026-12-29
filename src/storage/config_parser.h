#pragma once
// ============================================================================
// src/storage/config_parser.h — парсеры конфигурации и дефолтные файлы (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Спецификация:
//  - Разбор файла аппаратных настроек (теги вида [КЛЮЧ]=значение в начале
//    строки) с валидацией диапазонов GPIO, частот, режимов питания и ключа;
//  - Разбор файла расписания передач (общие параметры станции, индивидуальные
//    шаблоны сообщений после разделителя '|', дни недели, временные окна и
//    режимы запуска по сетке минут, паузе от конца TX или цепочке NEXT);
//  - Генерация стартовых образов файлов конфигурации, пустой таблицы
//    устройств и начального журнала при первом запуске на чистой Flash.
//
// Зависимости:
//   - Файлы: src/scheduler.h, src/diagnostics.h, src/modes/mode_iface.h,
//            src/config.h, src/vfo/vfo_dds.h
//   - Аппаратура/шины: нет (чистый разбор текстовых буферов)
//
// Порядок использования (API):
//   1. cfg_defaults() — инициализация структур конфигурации значениями
//      по умолчанию до чтения файлов;
//   2. cfg_parse_set() / cfg_parse_tx() — разбор буферов из RAM-диска при
//      загрузке в setup() и при обновлении файлов с ПК или из меню;
//   3. fm_default_*() — формирование начального содержимого файлов при
//      отсутствии сохранённых слотов во Flash.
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
  int8_t  pin_1wire;          // шина 1-Wire (DS18B20)     [PIN_1WIRE]
  int8_t  pin_gps_rx;         // UART RX GPS-модуля        [PIN_GPS_RX]
  int8_t  pin_gps_pps;        // импульс 1PPS GPS-модуля   [PIN_GPS_PPS]
  int8_t  pin_pwr_gps;        // ключ питания GPS-модуля   [PIN_PWR_GPS]
  int8_t  pin_bt_rx;          // UART RX модуля Bluetooth  [PIN_BT_RX]
  int8_t  pin_bt_tx;          // UART TX модуля Bluetooth  [PIN_BT_TX]

  uint8_t pwr_si_mode;        // 0=выкл, 1=авто, 2=всегда вкл [PWR_SI_MODE]
  uint8_t pwr_ds_mode;        // 0=выкл, 1=авто, 2=всегда вкл [PWR_DS_MODE]
  uint8_t pwr_bm_mode;        // 0=выкл, 1=авто, 2=всегда вкл [PWR_BM_MODE]
  uint8_t pwr_gps_mode;       // 0=выкл, 1=авто, 2=всегда вкл [PWR_GPS_MODE]
  bool    pwr_invert;         // инверсия уровней питания  [PWR_INV]
  int8_t  pin_led;            // светодиод                 [PIN_LED]  
  bool    led_invert;         // инверсия PIN_LED (LOW=вкл)[LED_INV]
  int8_t  subband_pins[4];    // коммутация ФНЧ            [PIN_SUBBAND_1..4]  
  bool    subband_binary;     // 0=прямой 1 из 4, 1=двоичный [SUBBAND_BIN]
  bool    subband_invert;     // инверсия уровней поддиап. [SUBBAND_INV]
  uint32_t subband_f1_hz;     // граница поддиапазона 1->2 [SUBBAND_F1]
  uint32_t subband_f2_hz;     // граница поддиапазона 2->3 [SUBBAND_F2]
  uint32_t subband_f3_hz;     // граница поддиапазона 3->4 [SUBBAND_F3]
  
  // Генератор  
  uint8_t  vfo_backend;       // 0=AUTO 1=DDS 2=SI5351      [VFO]  
  uint8_t  si5351_clk_out;    // выход Si5351 0..2          [SI5351_CLK_OUT]  
  uint32_t si5351_xtal_hz;    // кварц Si5351 25/27 МГц, Гц [SI5351_XTAL]
  int32_t  si5351_corr_ppb;   // коррекция Si5351, ppb      [SI5351_PPB]
  bool     vfo_reverse;       // зеркалирование тонов (LSB) [REVERSE]
  uint32_t panel_freq_hz;     // рабочая частота панели, Гц [FREQ_PANEL]

  // Сканирование  
  String  scan_exclude;       // пины-исключения I2C-скана [SCAN_EXCLUDE]  
  
  // Система  
  bool    debug_flag;         // отладочный вывод          [DEBUG]  
  int8_t  pin_rgb;            // пин WS2812B (-1 = выкл)   [PIN_RGB]
  int32_t xosc_corr_ppb;      // коррекция кварца RP2040, ppb [XOSC_PPB]  
  uint8_t clim_sample_min;    // интервал климат-замера    [CLIM_SAMPLE_MIN]  
  uint8_t log_format;         // формат LOG.TXT: 0=CSV, 1=таблица [LOG_FORMAT]  
  int16_t report_thr_x10;     // порог эпизодов авто-отчёта, x10 °C [REPORT_THR]
  bool    pdds_clean_snap;    // притяжка CW к чистым узлам [PDDS_CLEAN_SNAP]
  uint16_t pdds_snap_range_hz; // поле захвата притяжки, Гц [PDDS_SNAP_RANGE]

  // Переключатель режимов (Маяк / CW-передатчик) и валкодер
  int8_t  pin_mode_sw;        // тумблер на GND: LOW=CW-TX, HIGH=Маяк [PIN_MODE_SW]
  int8_t  pin_enc_a;          // фаза A валкодера                  [PIN_ENC_A]
  int8_t  pin_enc_b;          // фаза B валкодера                  [PIN_ENC_B]
  int8_t  pin_enc_btn;        // кнопка валкодера на GND           [PIN_ENC_BTN]
  uint16_t enc_div;           // коэф. деления энкодера 1..256     [ENC_DIV]

  // Внешний телеграфный ключ  
  int8_t  pin_key_dit;        // педаль «точка»/прямой ключ  [PIN_KEY_DIT]  
  int8_t  pin_key_dah;        // педаль «тире»               [PIN_KEY_DAH]  
  int8_t  pin_key_speed;      // ADC потенциометра скорости  [PIN_KEY_SPEED]  
  int8_t  pin_key_tone;       // PWM пищалки самоконтроля    [PIN_KEY_TONE]  
  uint8_t key_mode;           // 0..6                        [KEY_MODE]  
  uint8_t key_wpm;            // скорость, WPM               [KEY_WPM]  
  uint8_t key_wpm_min;        // мин. скорость потенциометра [KEY_WPM_MIN]
  uint8_t key_wpm_max;        // макс. скорость потенциометра[KEY_WPM_MAX]
  uint8_t key_weight;         // вес элементов, %            [KEY_WEIGHT]  
  uint16_t key_tone_hz;       // тон самоконтроля, Гц        [KEY_TONE_HZ]    
  uint16_t key_wd_s;          // сторож нажатия, с           [KEY_WD_S]    
  uint32_t key_freq_hz;       // частота работы ключом, Гц   [KEY_FREQ]    
                              // 0 = последняя CW-частота расписания

  // AX.25 / APRS (включая режим KISS TNC)
  uint32_t aprs_freq_hz;      // частота АПРС / KISS TNC, Гц [APRS_FREQ] (по умолч. 144800000)
  uint16_t aprs_baud;         // скорость АПРС: 300/600/1200/2400 [APRS_BAUD] (по умолч. 1200)
  String   ax25_dest_call;    // позывной назначения [AX25_DEST_CALL] (по умолч. "APRS")
  uint8_t  ax25_dest_ssid;    // SSID назначения 0..15 [AX25_DEST_SSID]
  bool     ax25_invert;       // инверсия mark/space [AX25_INVERT]
};  
  
// ----------------------------------------------------------------------------  
// Расписание (TX.TXT)  
// ----------------------------------------------------------------------------  
struct TxConfig {    
  String   callsign;          // позывной                  [CALL]    
  String   qth;               // QTH-локатор               [QTH]    
  String   msg_template;      // шаблон текста передачи    [MSG]    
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

