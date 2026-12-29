// ============================================================================
// src/storage/config_parser.cpp — реализация парсеров конфигурации и дефолтов
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "config_parser.h"    
#include "../diagnostics.h"    
#include "../modes/mode_iface.h"   // MODE_JTTY/RTTY/RSID    
#include "../config.h"  
#include "../vfo/vfo_dds.h"        // vfo_dds_pin_valid — класс пина PIN_FREQ_OUT

HwConfig hw_cfg;  
TxConfig tx_cfg;  
  
// ----------------------------------------------------------------------------  
// Вспомогательные функции разбора  
// ----------------------------------------------------------------------------  
  
// Поиск тега [ИМЯ] в тексте; возвращает значение до конца строки (обрезано).  
// Тег ищется только в начале строки — '[' в середине строки не тег.  
static bool find_tag(const char* text, uint32_t len, const char* tag,  
                     String* out) {  
  char pattern[24];  
  snprintf(pattern, sizeof(pattern), "[%s]", tag);  
  uint8_t plen = strlen(pattern);  
  
  for (uint32_t i = 0; i + plen <= len; i++) {  
    // Тег должен стоять в начале файла или строки  
    if (i > 0 && text[i-1] != '\n' && text[i-1] != '\r') continue;  
    if (memcmp(text + i, pattern, plen) != 0) continue;  
  
    // Значение: после ']' до конца строки, пропуская '=' и пробелы  
    uint32_t v = i + plen;  
    while (v < len && (text[v] == '=' || text[v] == ' ' || text[v] == '\t')) v++;  
    uint32_t e = v;  
    while (e < len && text[e] != '\n' && text[e] != '\r') e++;  
    // Обрезка хвостовых пробелов  
    while (e > v && (text[e-1] == ' ' || text[e-1] == '\t')) e--;  
  
    uint32_t n = e - v;  
    if (n > 1100) {                          // лимит [MSG] ~1024 + запас  
      Serial.printf("[CFG] значение [%s] обрезано: %lu > 1100\n",  
                    tag, (unsigned long)n);  
      n = 1100;  
    }  
    char tmp[1101];                          // стек ~1.1 КБ — допустимо  
    memcpy(tmp, text + v, n);  
    tmp[n] = 0;  
    *out = String(tmp);  
    return true;
  }  
  return false;  
}  
  
// Разбор пина: число или -1 (выключено)  
static int8_t parse_pin(const String& s, int8_t dfl) {  
  if (s.length() == 0) return dfl;  
  int v = s.toInt();  
  return (v >= -1 && v <= 29) ? (int8_t)v : dfl;  
}  
  
// Разбор маски дней: "1,3,5" → биты 1..7; "DAILY"/"0"/пусто → 0 (каждый день)  
static uint8_t parse_days(const String& s) {  
  if (s.length() == 0 || s == "0" ||  
      s.equalsIgnoreCase("DAILY")) return 0;  
  uint8_t mask = 0;  
  int from = 0;  
  while (from < (int)s.length()) {  
    int comma = s.indexOf(',', from);  
    String tok = (comma < 0) ? s.substring(from) : s.substring(from, comma);  
    int d = tok.toInt();  
    if (d >= 1 && d <= 7) mask |= (1 << d);  
    if (comma < 0) break;  
    from = comma + 1;  
  }  
  return mask;  
}  
  
// Разбор "ЧЧ:ММ" → час и минута  
static void parse_hm(const String& s, uint8_t* h, uint8_t* m) {  
  int colon = s.indexOf(':');  
  if (colon < 0) { *h = 0; *m = 0; return; }  
  *h = (uint8_t)constrain(s.substring(0, colon).toInt(), 0, 23);  
  *m = (uint8_t)constrain(s.substring(colon + 1).toInt(), 0, 59);  
}  
  
// ----------------------------------------------------------------------------  
// Значения по умолчанию  
// ----------------------------------------------------------------------------  
void cfg_defaults(HwConfig* hw, TxConfig* tx) {  
  memset(hw, 0, sizeof(*hw));  
  hw->pin_freq_out   = DEF_PIN_FREQ_OUT;
  hw->pin_amp_act    = DEF_PIN_AMP_ACT;
  hw->pin_pwr_si     = -1;  
  hw->pin_pwr_ds     = -1;  
  hw->pin_pwr_bm     = -1;  
  hw->pin_1wire      = -1;  
  hw->pin_gps_rx     = -1;
  hw->pin_gps_pps    = -1;
  hw->pin_pwr_gps    = -1;
  hw->pin_bt_rx      = -1;
  hw->pin_bt_tx      = -1;
  hw->pwr_si_mode    = 1;           // 1 = авто по требованию
  hw->pwr_ds_mode    = 1;
  hw->pwr_bm_mode    = 1;
  hw->pwr_gps_mode   = 1;
  hw->pwr_invert     = false;       // 0 = прямой HIGH
  hw->pin_led        = -1;  
  hw->led_invert     = false;       // 0 = прямой HIGH
  for (int i = 0; i < 4; i++) hw->subband_pins[i] = -1;  
  hw->subband_binary = false;       // 0 = прямой 1 из 4
  hw->subband_invert = false;       // 0 = прямой HIGH
  hw->subband_f1_hz  = 4000000UL;   // 4 МГц
  hw->subband_f2_hz  = 11000000UL;  // 11 МГц
  hw->subband_f3_hz  = 22000000UL;  // 22 МГц
  hw->vfo_backend     = 0;           // AUTO
  hw->vfo_reverse     = false;       // 0 = обычный порядок тонов (USB)
  hw->si5351_clk_out  = 0;  
  hw->si5351_xtal_hz  = 25000000UL;  // кварц Si5351 по умолчанию 25 МГц
  hw->si5351_corr_ppb = 0;           // независимая коррекция частоты Si5351, ppb
  hw->panel_freq_hz   = 14075300UL;  // рабочая частота панели по умолчанию
  hw->debug_flag     = true;  
  hw->pin_rgb        = 23;          // 16 = RP2040-Zero, 23 = YD-RP2040, -1 = выкл
  hw->xosc_corr_ppb  = 0;  
  hw->clim_sample_min = 10;  
  hw->log_format      = 0;          // CSV    
  hw->report_thr_x10  = 0;          // 0.0 °C — порог эпизодов авто-отчёта    
  hw->pdds_clean_snap = true;       // притяжка CW к чистым узлам включена
  hw->pdds_snap_range_hz = 100;     // поле захвата притяжки, Гц
  hw->pin_mode_sw    = -1;          // -1 = тумблер не назначен (гибридный режим)
  hw->pin_enc_a      = -1;
  hw->pin_enc_b      = -1;
  hw->pin_enc_btn    = -1;
  hw->enc_div        = 4;           // 4 фронта квадратуры на 1 шаг (1..256)
  hw->pin_key_dit    = DEF_PIN_KEY_DIT;  
  hw->pin_key_dah    = DEF_PIN_KEY_DAH;  
  hw->pin_key_speed  = DEF_PIN_KEY_SPEED;  
  hw->pin_key_tone   = DEF_PIN_KEY_TONE;  
  hw->key_mode       = DEF_KEY_MODE;  
  hw->key_wpm        = DEF_KEY_WPM;  
  hw->key_wpm_min    = 10;          // нижний предел потенциометра скорости, WPM
  hw->key_wpm_max    = 60;          // верхний предел потенциометра скорости, WPM
  hw->key_weight     = DEF_KEY_WEIGHT;  
  hw->key_tone_hz    = DEF_KEY_TONE_HZ;  
  hw->key_wd_s       = DEF_KEY_WD_S;    
  hw->key_freq_hz    = DEF_KEY_FREQ_HZ;    
  hw->aprs_freq_hz   = 144800000UL; // 144.800 МГц УКВ APRS по умолчанию
  hw->aprs_baud      = 1200;        // 1200 бод AFSK Bell 202 по умолчанию
  hw->ax25_dest_call = DEF_AX25_DEST_CALL;
  hw->ax25_dest_ssid = DEF_AX25_DEST_SSID;
  hw->ax25_invert    = (DEF_AX25_INVERT != 0);
  tx->callsign     = "NOCALL";    
  tx->qth          = "XX00XX";    
  tx->msg_template = "DE {CALL}/B {LOC}";   // дефолт = старое поведение build_tx_message    
  memset(tx->tasks, 0, sizeof(tx->tasks));
}  
  
// ----------------------------------------------------------------------------  
// Парсер SET.TXT  
// ----------------------------------------------------------------------------  
bool cfg_parse_set(const uint8_t* data, uint32_t len, HwConfig* hw) {  
  const char* t = (const char*)data;  
  String s;

  if (find_tag(t, len, "PIN_FREQ_OUT", &s)) {
    int8_t pin = parse_pin(s, hw->pin_freq_out);
    hw->pin_freq_out = pin;
    // Класс пина определяет DDS-топологию при загрузке:
    // GPOUT (21/23/24/25) -> clk_gpout DDS; иной GPIO -> PIO-DDS; -1 -> DDS off.
    // Смена класса требует ребута — проверяется в st_config_update().
    if (pin >= 0 && !vfo_dds_pin_valid((uint8_t)pin)) {  
      static int s_last_pin = -2;   // -2: первый парсинг всегда печатает  
      if (pin != s_last_pin) {  
        s_last_pin = pin;  
        Serial.printf("[CFG] PIN_FREQ_OUT=%d — не GPOUT-пин, режим PIO-DDS (pll_sys автотюн)\n",  
                      (int)pin);  
      }  
    }
  }
  if (find_tag(t, len, "PIN_AMP_ACT",  &s)) hw->pin_amp_act  = parse_pin(s, hw->pin_amp_act);
  if (find_tag(t, len, "PIN_PWR_SI",   &s)) hw->pin_pwr_si   = parse_pin(s, hw->pin_pwr_si);
  if (find_tag(t, len, "PIN_PWR_DS",   &s)) hw->pin_pwr_ds   = parse_pin(s, hw->pin_pwr_ds);
  if (find_tag(t, len, "PIN_PWR_BM",   &s)) hw->pin_pwr_bm   = parse_pin(s, hw->pin_pwr_bm);
  if (find_tag(t, len, "PIN_1WIRE",    &s)) hw->pin_1wire    = parse_pin(s, hw->pin_1wire);
  if (find_tag(t, len, "PIN_GPS_RX",   &s)) hw->pin_gps_rx   = parse_pin(s, hw->pin_gps_rx);
  if (find_tag(t, len, "PIN_GPS_PPS",  &s)) hw->pin_gps_pps  = parse_pin(s, hw->pin_gps_pps);
  if (find_tag(t, len, "PIN_PWR_GPS",  &s)) hw->pin_pwr_gps  = parse_pin(s, hw->pin_pwr_gps);
  if (find_tag(t, len, "PIN_BT_RX",    &s)) hw->pin_bt_rx    = parse_pin(s, hw->pin_bt_rx);
  if (find_tag(t, len, "PIN_BT_TX",    &s)) hw->pin_bt_tx    = parse_pin(s, hw->pin_bt_tx);
  if (find_tag(t, len, "PWR_SI_MODE",  &s)) hw->pwr_si_mode  = (uint8_t)constrain(s.toInt(), 0, 2);
  if (find_tag(t, len, "PWR_DS_MODE",  &s)) hw->pwr_ds_mode  = (uint8_t)constrain(s.toInt(), 0, 2);
  if (find_tag(t, len, "PWR_BM_MODE",  &s)) hw->pwr_bm_mode  = (uint8_t)constrain(s.toInt(), 0, 2);
  if (find_tag(t, len, "PWR_GPS_MODE", &s)) hw->pwr_gps_mode = (uint8_t)constrain(s.toInt(), 0, 2);
  if (find_tag(t, len, "PWR_INV",      &s)) hw->pwr_invert   = (s.toInt() != 0);
  if (find_tag(t, len, "PIN_LED",      &s)) hw->pin_led      = parse_pin(s, hw->pin_led);
  if (find_tag(t, len, "LED_INV",      &s)) hw->led_invert   = (s.toInt() != 0);
  
  for (int i = 0; i < 4; i++) {  
    char tag[20]; snprintf(tag, sizeof(tag), "PIN_SUBBAND_%d", i + 1);  
    if (find_tag(t, len, tag, &s)) hw->subband_pins[i] = parse_pin(s, hw->subband_pins[i]);  
  }  
  if (find_tag(t, len, "SUBBAND_BIN",  &s)) hw->subband_binary = (s.toInt() != 0);
  if (find_tag(t, len, "SUBBAND_INV",  &s)) hw->subband_invert = (s.toInt() != 0);
  if (find_tag(t, len, "SUBBAND_F1",   &s)) {
    unsigned long f = strtoul(s.c_str(), NULL, 10);
    if (f >= 8000UL && f <= 256000000UL) hw->subband_f1_hz = (uint32_t)f;
  }
  if (find_tag(t, len, "SUBBAND_F2",   &s)) {
    unsigned long f = strtoul(s.c_str(), NULL, 10);
    if (f >= 8000UL && f <= 256000000UL) hw->subband_f2_hz = (uint32_t)f;
  }
  if (find_tag(t, len, "SUBBAND_F3",   &s)) {
    unsigned long f = strtoul(s.c_str(), NULL, 10);
    if (f >= 8000UL && f <= 256000000UL) hw->subband_f3_hz = (uint32_t)f;
  }
  
  if (find_tag(t, len, "VFO", &s)) {  
    if      (s.equalsIgnoreCase("DDS"))    hw->vfo_backend = 1;  
    else if (s.equalsIgnoreCase("SI5351")) hw->vfo_backend = 2;  
    else                                   hw->vfo_backend = 0; // AUTO  
  }  
  if (find_tag(t, len, "SI5351_CLK_OUT", &s))  
    hw->si5351_clk_out = (uint8_t)constrain(s.toInt(), 0, 2);
  if (find_tag(t, len, "SI5351_XTAL", &s)) {
    unsigned long xt = strtoul(s.c_str(), NULL, 10);
    if (xt == 25UL || xt == 27UL) xt *= 1000000UL;
    if (xt >= 20000000UL && xt <= 30000000UL) hw->si5351_xtal_hz = (uint32_t)xt;
  }
  if (find_tag(t, len, "SI5351_PPB", &s))
    hw->si5351_corr_ppb = constrain(s.toInt(), -100000, 100000);
  if (find_tag(t, len, "REVERSE", &s))  
    hw->vfo_reverse = (s.toInt() != 0);
  if (find_tag(t, len, "FREQ_PANEL", &s)) {
    unsigned long f = strtoul(s.c_str(), NULL, 10);
    if (f >= 8000UL && f <= 256000000UL)
      hw->panel_freq_hz = (uint32_t)f;
  }
  if (find_tag(t, len, "SCAN_EXCLUDE", &s)) hw->scan_exclude = s;  
  if (find_tag(t, len, "DEBUG", &s))        hw->debug_flag = (s.toInt() != 0);  
  if (find_tag(t, len, "LED_ENABLE", &s) && s.toInt() == 0) hw->pin_rgb = -1;
  if (find_tag(t, len, "RGB_ENABLE", &s) && s.toInt() == 0) hw->pin_rgb = -1;
  if (find_tag(t, len, "PIN_RGB", &s))      hw->pin_rgb    = parse_pin(s, hw->pin_rgb);
  if (find_tag(t, len, "XOSC_PPB", &s))  
    hw->xosc_corr_ppb = constrain(s.toInt(), -100000, 100000);  
  if (find_tag(t, len, "CLIM_SAMPLE_MIN", &s))  
    hw->clim_sample_min = (uint8_t)constrain(s.toInt(), 1, 60);  
  if (find_tag(t, len, "LOG_FORMAT", &s))    
    hw->log_format = (uint8_t)constrain(s.toInt(), 0, 1);   // 0=CSV 1=таблица    
  if (find_tag(t, len, "REPORT_THR", &s))    
    hw->report_thr_x10 = (int16_t)constrain(s.toInt(), -500, 500); // x10 °C    
  if (find_tag(t, len, "PDDS_CLEAN_SNAP", &s))  
    hw->pdds_clean_snap = (s.toInt() != 0);   // 1=притяжка CW к чистым узлам
  if (find_tag(t, len, "PDDS_SNAP_RANGE", &s))    
    hw->pdds_snap_range_hz = (uint16_t)constrain(s.toInt(), 0, 5000); // поле захвата, Гц  

  // --- Переключатель режимов (LOW на GND = CW-передатчик, HIGH = Маяк) и валкодер ---
  if (find_tag(t, len, "PIN_MODE_SW",   &s)) hw->pin_mode_sw   = parse_pin(s, hw->pin_mode_sw);
  if (find_tag(t, len, "PIN_ENC_A",     &s)) hw->pin_enc_a     = parse_pin(s, hw->pin_enc_a);
  if (find_tag(t, len, "PIN_ENC_B",     &s)) hw->pin_enc_b     = parse_pin(s, hw->pin_enc_b);
  if (find_tag(t, len, "PIN_ENC_BTN",   &s)) hw->pin_enc_btn   = parse_pin(s, hw->pin_enc_btn);
  if (find_tag(t, len, "ENC_DIV",       &s))
    hw->enc_div = (uint16_t)constrain(s.toInt(), 1, 256);

  // --- Внешний телеграфный ключ ---  
  if (find_tag(t, len, "PIN_KEY_DIT",   &s)) hw->pin_key_dit   = parse_pin(s, hw->pin_key_dit);  
  if (find_tag(t, len, "PIN_KEY_DAH",   &s)) hw->pin_key_dah   = parse_pin(s, hw->pin_key_dah);  
  if (find_tag(t, len, "PIN_KEY_SPEED", &s)) hw->pin_key_speed = parse_pin(s, hw->pin_key_speed);  
  if (find_tag(t, len, "PIN_KEY_TONE",  &s)) hw->pin_key_tone  = parse_pin(s, hw->pin_key_tone);  
  if (find_tag(t, len, "KEY_MODE", &s))  
    hw->key_mode = (uint8_t)constrain(s.toInt(), 0, 6);  
  if (find_tag(t, len, "KEY_WPM", &s))  
    hw->key_wpm = (uint8_t)constrain(s.toInt(), 5, 60);  
  if (find_tag(t, len, "KEY_WPM_MIN", &s))
    hw->key_wpm_min = (uint8_t)constrain(s.toInt(), 5, 60);
  if (find_tag(t, len, "KEY_WPM_MAX", &s))
    hw->key_wpm_max = (uint8_t)constrain(s.toInt(), 5, 60);
  if (hw->key_wpm_min > hw->key_wpm_max) {
    uint8_t tmp = hw->key_wpm_min;
    hw->key_wpm_min = hw->key_wpm_max;
    hw->key_wpm_max = tmp;
  }
  if (find_tag(t, len, "KEY_WEIGHT", &s))  
    hw->key_weight = (uint8_t)constrain(s.toInt(), 50, 150);  
  if (find_tag(t, len, "KEY_TONE_HZ", &s))  
    hw->key_tone_hz = (uint16_t)constrain(s.toInt(), 200, 2000);  
  if (find_tag(t, len, "KEY_WD_S", &s))      
    hw->key_wd_s = (uint16_t)constrain(s.toInt(), 10, 300);      
  if (find_tag(t, len, "KEY_FREQ", &s))    
    hw->key_freq_hz = (uint32_t)constrain(s.toInt(), 0, 500000000);    
  
  // Валидация пинов ключа: dit==dah бессмысленно; ADC только 26..28  
  if (hw->pin_key_dit >= 0 && hw->pin_key_dit == hw->pin_key_dah) {  
    Serial.println(F("[CFG] PIN_KEY_DIT==PIN_KEY_DAH — ключ отключён"));  
    hw->key_mode = 0;  
  }  
  if (hw->pin_key_speed >= 0 && (hw->pin_key_speed < 26 || hw->pin_key_speed > 28)) {  
    Serial.printf("[CFG] PIN_KEY_SPEED=%d — не ADC-пин (26..28), игнор\n",  
                  (int)hw->pin_key_speed);  
    hw->pin_key_speed = -1;  
  }  
  if (hw->key_mode != 0 && hw->pin_key_dit < 0 && hw->pin_key_dah < 0) {    
    Serial.println(F("[CFG] KEY_MODE>0, но пины ключа не заданы — ключ отключён"));    
    hw->key_mode = 0;    
  }    
  // Ямбик/ультиматик/plain — двухпедальные: без второй педали бессмысленны    
  if ((hw->key_mode == 1 || hw->key_mode == 2 ||    
       hw->key_mode == 5 || hw->key_mode == 6) &&    
      (hw->pin_key_dit < 0 || hw->pin_key_dah < 0)) {    
    Serial.println(F("[CFG] режим требует обеих педалей (DIT+DAH) — ключ отключён"));    
    hw->key_mode = 0;    
  } 

  // --- AX.25 / APRS (KISS TNC) ---
  if (find_tag(t, len, "APRS_FREQ", &s)) {
    unsigned long f = strtoul(s.c_str(), NULL, 10);
    if (f >= 8000UL && f <= 256000000UL) hw->aprs_freq_hz = (uint32_t)f;
  }
  if (find_tag(t, len, "APRS_BAUD", &s)) {
    int b = s.toInt();
    if (b == 300 || b == 600 || b == 1200 || b == 2400) hw->aprs_baud = (uint16_t)b;
  }
  if (find_tag(t, len, "AX25_DEST_CALL", &s)) {
    s.toUpperCase();
    if (s.length() > 6) s = s.substring(0, 6);   // AX.25 callsign — до 6 символов
    hw->ax25_dest_call = s;
  }
  if (find_tag(t, len, "AX25_DEST_SSID", &s))
    hw->ax25_dest_ssid = (uint8_t)constrain(s.toInt(), 0, 15);
  if (find_tag(t, len, "AX25_INVERT", &s)) hw->ax25_invert = (s.toInt() != 0);
  // Страховка: поля, читаемые солвером PDDS, всегда в валидном диапазоне —  
  // даже если hw пришёл с мусором (бинарный restore, пропущенный cfg_defaults).  
  hw->pdds_snap_range_hz = (uint16_t)constrain((int)hw->pdds_snap_range_hz, 0, 5000);  
  
  return true;   
}  
  
// ----------------------------------------------------------------------------  
// Парсер TX.TXT  
// Формат задачи: [TASK_XX]=МОДА,ДНИ,СТАРТ,СТОП,ИНТЕРВАЛ,ЧАСТОТА[,ПАРАМ[,БОД[,РАЗНОС]]]      
//   МОДА      — CW | JTTY | RTTY | RSID | HELL | WHELL | AX25
//   ПАРАМ     — опционально: CW — WPM; RSID — код моды (напр. 39 = RTTY-45);
//               AX25 — не используется
//   БОД       — только RTTY: скорость в бодах (45, 45.45, 50); 0/пропуск = 45.45  
//   РАЗНОС    — только RTTY: Гц со знаком; <0 = инверсия; 0/пропуск = 170
//   ДНИ       — 1,3,5 или DAILY  
//   СТАРТ/СТОП— ЧЧ:ММ (окно включительно)  
//   ИНТЕРВАЛ  — минуты по сетке от СТАРТ (0 = разовая);  
//               Sxx — пауза xx секунд от конца предыдущей TX («активный» режим)
//   ЧАСТОТА   — Гц  
// ----------------------------------------------------------------------------  
bool cfg_parse_tx(const uint8_t* data, uint32_t len, TxConfig* tx) {    
  const char* t = (const char*)data;    
  String s;    
    
  memset(tx->tasks, 0, sizeof(tx->tasks));   // удалённые из файла задачи не должны жить  
    
  if (find_tag(t, len, "CALL", &s)) tx->callsign = s;      
  if (find_tag(t, len, "QTH",  &s)) tx->qth      = s;    
  if (find_tag(t, len, "MSG",  &s)) tx->msg_template = s;   // шаблон текста TX 
  
  for (int i = 0; i < MAX_SCHEDULE_TASKS; i++) {  
    char tag[16]; snprintf(tag, sizeof(tag), "TASK_%02d", i);  
    if (!find_tag(t, len, tag, &s)) continue;  

    TaskItem* it = &tx->tasks[i];      

    // Отделяем индивидуальный текст после '|' (если есть) и находим его срез в буфере t
    int pipe_pos = s.indexOf('|');
    String head = (pipe_pos >= 0) ? s.substring(0, pipe_pos) : s;
    head.trim();
    if (pipe_pos >= 0) {
      String custom = s.substring(pipe_pos + 1);
      custom.trim();
      if (custom.length() > 0) {
        // Ищем позицию строки [TASK_XX] и символа '|' в исходном буфере data
        char pat[16]; snprintf(pat, sizeof(pat), "[%s]", tag);
        for (uint32_t p = 0; p + 8 < len; p++) {
          if (p > 0 && t[p - 1] != '\n' && t[p - 1] != '\r') continue;
          if (memcmp(t + p, pat, 9) != 0) continue;
          uint32_t q = p + 9;
          while (q < len && t[q] != '|' && t[q] != '\n' && t[q] != '\r') q++;
          if (q < len && t[q] == '|') {
            q++;
            while (q < len && (t[q] == ' ' || t[q] == '\t')) q++;
            uint32_t e = q;
            while (e < len && t[e] != '\n' && t[e] != '\r') e++;
            while (e > q && (t[e - 1] == ' ' || t[e - 1] == '\t')) e--;
            if (e > q) {
              it->msg_offset = (uint16_t)q;
              it->msg_len    = (uint16_t)(e - q);
            }
          }
          break;
        }
      }
    }
  
    // Разбор полей до '|' через запятую (6 обязательных + до 3 опциональных)      
    String f[9]; int nf = 0, from = 0;      
    while (from <= (int)head.length() && nf < 9) {      
      int c = head.indexOf(',', from);      
      f[nf] = (c < 0) ? head.substring(from) : head.substring(from, c);      
      f[nf].trim();
      nf++;
      if (c < 0) break;      
      from = c + 1;      
    }      
    if (nf < 6) continue; 
      
    // Мода по имени; OFF/неизвестная — задача пропускается (active остаётся 0)      
    if      (f[0].equalsIgnoreCase("CW"))   it->mode = MODE_CW;
    else if (f[0].equalsIgnoreCase("JTTY")) it->mode = MODE_JTTY;
    else if (f[0].equalsIgnoreCase("RTTY")) it->mode = MODE_RTTY;
    else if (f[0].equalsIgnoreCase("RSID")) it->mode = MODE_RSID;
    else if (f[0].equalsIgnoreCase("HELL")) it->mode = MODE_HELL;
    else if (f[0].equalsIgnoreCase("WHELL")) it->mode = MODE_WHELL;
    else if (f[0].equalsIgnoreCase("AX25"))  it->mode = MODE_AX25;
    else if (f[0].equalsIgnoreCase("OLIVIA"))   it->mode = MODE_OLIVIA;
    else if (f[0].equalsIgnoreCase("CONTESTIA"))it->mode = MODE_CONTESTIA;
    else if (f[0].equalsIgnoreCase("MFSK") || f[0].equalsIgnoreCase("MFSK16")) it->mode = MODE_MFSK16;
    else if (f[0].equalsIgnoreCase("THOR"))     it->mode = MODE_THOR;
    else if (f[0].equalsIgnoreCase("DOMINOEX")) it->mode = MODE_DOMINOEX;
    else if (f[0].equalsIgnoreCase("FSQ"))      it->mode = MODE_FSQ;
    else if (f[0].equalsIgnoreCase("IFKP"))     it->mode = MODE_IFKP;
    else if (f[0].equalsIgnoreCase("NAVTEX"))   it->mode = MODE_NAVTEX;
    else if (f[0].equalsIgnoreCase("WSPR"))     it->mode = MODE_WSPR;
    else if (f[0].equalsIgnoreCase("QRSS"))     it->mode = MODE_QRSS;
    else if (f[0].equalsIgnoreCase("DFCW"))   { it->mode = MODE_QRSS; it->param = 103; }
    else if (f[0].equalsIgnoreCase("FSKCW"))  { it->mode = MODE_QRSS; it->param = 203; }
    else if (f[0].equalsIgnoreCase("FT8"))      it->mode = MODE_FT8;
    else if (f[0].equalsIgnoreCase("FT4"))    { it->mode = MODE_FT8;  it->param = 4; }
    else if (f[0].equalsIgnoreCase("JS8"))    { it->mode = MODE_FT8;  it->param = 10; }
    else if (f[0].equalsIgnoreCase("PSK31"))    it->mode = MODE_PSK31;
    else if (f[0].equalsIgnoreCase("SSTV"))     it->mode = MODE_SSTV;
    else continue;
      
    it->active = true;   // только после успешного разбора моды
    
    if (f[1].equalsIgnoreCase("NEXT") || f[1].equalsIgnoreCase("CHAIN")) {
      it->is_next = true;
      it->days    = 0;
    } else {
      it->is_next = false;
      it->days    = parse_days(f[1]);    
    }
    parse_hm(f[2], &it->start_hour, &it->start_min);    
    parse_hm(f[3], &it->end_hour,   &it->end_min);    
    // ИНТЕРВАЛ: "Sxx" — пауза xx сек от конца TX; число — минуты по сетке  
    if (f[4].charAt(0) == 'S' || f[4].charAt(0) == 's') {  
      it->interval_sec = (uint16_t)constrain(f[4].substring(1).toInt(), 0, 65535);  
      it->interval_min = 0;  
    } else {  
      it->interval_min = (uint16_t)constrain(f[4].toInt(), 0, 1440);  
      it->interval_sec = 0;  
    } 
    it->freq_hz      = (uint32_t)f[5].toInt();  
    if (it->freq_hz == 0) { it->active = false; continue; }  // задача без частоты — не активируем  
    if (nf > 6 && f[6].length()) {
      it->param      = (uint16_t)f[6].toInt();               // код RSID / WPM / дБм / подрежим
    }
  
    // RTTY-параметры (только для MODE_RTTY; 0 = дефолт):  
    //   Поддерживаем и 9 полей (...,0,45.45,170), и 8 полей (...,45.45,170 / ...,4545,170)
    if (it->mode == MODE_RTTY) {  
      int idx_baud  = (nf == 8) ? 6 : 7;
      int idx_shift = (nf == 8) ? 7 : 8;
      if (nf > idx_baud && f[idx_baud].length()) {  
        int dot = f[idx_baud].indexOf('.');  
        long whole = (dot < 0) ? f[idx_baud].toInt() : f[idx_baud].substring(0, dot).toInt();  
        long frac100 = 0;  
        if (dot >= 0) {  
          String fr = f[idx_baud].substring(dot + 1);  
          while (fr.length() < 2) fr += '0';  
          frac100 = fr.substring(0, 2).toInt();  
        }  
        long bx = (dot < 0 && whole >= 1000) ? whole : (whole * 100 + frac100);
        it->rtty_baud_x100 = (uint16_t)constrain(bx, 1000, 30000);  
      }  
      if (nf > idx_shift && f[idx_shift].length()) {  
        int sh = f[idx_shift].toInt();  
        if (sh != 0)  
          it->rtty_shift_hz = (int16_t)constrain(sh, -2000, 2000);  
      }  
    }  
  }    
  return true;    
}  
  
// ----------------------------------------------------------------------------  
// Генераторы содержимого по умолчанию  
// ----------------------------------------------------------------------------  
static uint32_t put_str(uint8_t* buf, const char* s) {  
  uint32_t n = strlen(s);  
  memcpy(buf, s, n);  
  return n;  
}  
  
void fm_default_set_txt(uint8_t* buf, uint32_t* out_len) {  
  *out_len = put_str(buf,    
    "; RP2040_CW_Beacon — конфигурация оборудования (SET.TXT)\r\n"
    "\r\n"
    ";=== 1. ВЧ-тракт, синтезатор и калибровка ===\r\n"
    "; VFO: AUTO | DDS | SI5351; PIN_FREQ_OUT: 21/23/24/25=GPOUT, иные=PIO, -1=выкл\r\n"
    "[VFO]=AUTO\r\n"
    "[PIN_FREQ_OUT]=5\r\n"
    "[SI5351_CLK_OUT]=0\r\n"
    "; SI5351_XTAL: кварц Si5351, Гц (25000000 или 27000000); SI5351_PPB: коррекция Si5351 (±100000)\r\n"
    "[SI5351_XTAL]=25000000\r\n"
    "[SI5351_PPB]=0\r\n"
    "; XOSC_PPB: коррекция кварца 12 МГц RP2040 (+N понижает выходную частоту)\r\n"
    "[XOSC_PPB]=28200\r\n"
    "; REVERSE: 0=USB (норма), 1=LSB (зеркалирование тонов); FREQ_PANEL: частота панели, Гц\r\n"
    "[REVERSE]=0\r\n"
    "[FREQ_PANEL]=14065000\r\n"
    "; PDDS_CLEAN_SNAP: 1=притяжка CW к чистым узлам в пределах PDDS_SNAP_RANGE (0..5000 Гц)\r\n"
    "[PDDS_CLEAN_SNAP]=1\r\n"
    "[PDDS_SNAP_RANGE]=500\r\n"
    "\r\n"
    ";=== 2. Усилитель мощности и ключи питания ===\r\n"
    "; PWR_*_MODE: 0=выкл, 1=авто по требованию, 2=всегда вкл; PWR_INV: 0=HIGH, 1=LOW\r\n"
    "[PIN_AMP_ACT]=-1\r\n"
    "[PWR_INV]=0\r\n"
    "[PIN_PWR_SI]=-1\r\n"
    "[PWR_SI_MODE]=1\r\n"
    "[PIN_PWR_DS]=-1\r\n"
    "[PWR_DS_MODE]=1\r\n"
    "[PIN_PWR_BM]=-1\r\n"
    "[PWR_BM_MODE]=1\r\n"
    "[PIN_PWR_GPS]=-1\r\n"
    "[PWR_GPS_MODE]=1\r\n"
    "\r\n"
    ";=== 3. Коммутация поддиапазонов ФНЧ / ДПФ ===\r\n"
    "; SUBBAND_BIN: 0=1 из 4, 1=двоичный 1..4; SUBBAND_INV: 0=HIGH, 1=LOW\r\n"
    "[PIN_SUBBAND_1]=-1\r\n"
    "[PIN_SUBBAND_2]=-1\r\n"
    "[PIN_SUBBAND_3]=-1\r\n"
    "[PIN_SUBBAND_4]=-1\r\n"
    "[SUBBAND_BIN]=0\r\n"
    "[SUBBAND_INV]=0\r\n"
    "[SUBBAND_F1]=4000000\r\n"
    "[SUBBAND_F2]=11000000\r\n"
    "[SUBBAND_F3]=22000000\r\n"
    "\r\n"
    ";=== 4. Датчики, GPS и Bluetooth (JDY-33) ===\r\n"
    "[PIN_1WIRE]=-1\r\n"
    "[PIN_GPS_RX]=-1\r\n"
    "[PIN_GPS_PPS]=-1\r\n"
    "[PIN_BT_RX]=-1\r\n"
    "[PIN_BT_TX]=-1\r\n"
    "\r\n"
    ";=== 5. Индикация, тумблер и валкодер ===\r\n"
    "; PIN_RGB: 16=RP2040-Zero, 23=YD-RP2040, -1=выкл; ENC_DIV: 4=мех, 32..128=оптический\r\n"
    "[PIN_RGB]=23\r\n"
    "[PIN_LED]=25\r\n"
    "[LED_INV]=0\r\n"
    "[PIN_MODE_SW]=-1\r\n"
    "[PIN_ENC_A]=-1\r\n"
    "[PIN_ENC_B]=-1\r\n"
    "[PIN_ENC_BTN]=-1\r\n"
    "[ENC_DIV]=4\r\n"
    "\r\n"
    ";=== 6. Внешний телеграфный ключ ===\r\n"
    "; KEY_MODE: 0=off, 1=iambicA, 2=iambicB, 3=straight, 4=bug, 5=ultimatic, 6=plain\r\n"
    "[PIN_KEY_DIT]=-1\r\n"
    "[PIN_KEY_DAH]=-1\r\n"
    "[PIN_KEY_SPEED]=-1\r\n"
    "[PIN_KEY_TONE]=-1\r\n"
    "[KEY_MODE]=1\r\n"
    "[KEY_WPM]=20\r\n"
    "[KEY_WPM_MIN]=10\r\n"
    "[KEY_WPM_MAX]=40\r\n"
    "[KEY_WEIGHT]=100\r\n"
    "[KEY_TONE_HZ]=700\r\n"
    "[KEY_WD_S]=60\r\n"
    "[KEY_FREQ]=14075000\r\n"
    "\r\n"
    ";=== 7. Система и AX.25 / APRS ===\r\n"
    "[SCAN_EXCLUDE]=16,25\r\n"
    "[LOG_FORMAT]=0\r\n"
    "[DEBUG]=1\r\n"
    "; APRS_FREQ: частота АПРС / KISS TNC, Гц (144800000=УКВ, 10147600=КВ); APRS_BAUD: 1200 или 300\r\n"
    "[APRS_FREQ]=144800000\r\n"
    "[APRS_BAUD]=1200\r\n"
    "[AX25_DEST_CALL]=APRS\r\n"
    "[AX25_DEST_SSID]=0\r\n"
    "[AX25_INVERT]=0\r\n"
  );
}
  
void fm_default_tx_txt(uint8_t* buf, uint32_t* out_len) {    
  *out_len = put_str(buf,    
    "; Расписание передач\r\n"    
    "; [TASK_XX]=МОДА,ДНИ,СТАРТ,СТОП,ИНТЕРВАЛ,ЧАСТОТА_ГЦ[,ПАРАМ]\r\n"        
    "; МОДА: CW(WPM в ПАРАМ) | JTTY | RTTY | HELL | WHELL | AX25 | OLIVIA | CONTESTIA | MFSK16 | THOR | DOMINOEX | FSQ | IFKP | OFF\r\n" 
    "; ИНТЕРВАЛ: минуты — сетка от СТАРТ (ленивый маяк);\r\n"  
    ";           Sxx — пауза xx сек от конца предыдущей TX (активный маяк)\r\n"  
    "; например [TASK_00]=CW,DAILY,08:00,20:00,60,14097000,15\r\n"    
    ";          [TASK_01]=JTTY,DAILY,00:00,23:59,S300,3600000\r\n"    
    "; RTTY: +БОД,РАЗНОС — [TASK_02]=RTTY,DAILY,00:00,23:59,S300,14080000,0,45.45,-170\r\n"  
    ";   БОД: 45, 45.45, 50... (0 = 45.45); РАЗНОС: Гц, <0 = инверсия (0 = 170)\r\n"
    "; HELL: Feld Hell 122.5 бод (experimental), латиница, текст <= 256 симв.\r\n"  
    "; WHELL: текст на водопаде, 14 тонов x 200 Гц, ~30 с/симв., текст <= 64\r\n"
    "; OFF в поле МОДА — задача выключена (парсер пропускает)\r\n"    
    "; [MSG] — шаблон текста передачи, макросы:\r\n"      
    ";   {CALL} {LOC} {FREQ} {MODE} {WPM} {SEQ} {TIME} {DATE} {UP} {TEMP}\r\n"      
    ";   секвенсор: {CAR=сек} {PAUSE=сек} {REP=N} {RSID}\r\n"  
    ";   {{ }} — литералы скобок; неизвестный макрос остаётся как есть\r\n"
    "[CALL]=N0CALL\r\n"        
    "[QTH]=XX00XX\r\n"        
    "[MSG]=VVV VVV DE {CALL}/B DE {CALL}/B {LOC} TESTING BEACON K\r\n"    
    "[TASK_00]=CW,DAILY,00:00,23:59,S30,14065000\r\n");
}
  
// Реализация fm_default_readme_txt() и fm_readme_data() (Flash rodata, до 24 КБ)
// вынесена в src/storage/readme_text.cpp
void fm_default_devices(uint8_t* buf, uint32_t* out_len) {  
  memset(buf, 0, 64);           // пустая таблица → board_init сделает скан  
  *out_len = 64;  
}  
  
void fm_default_log(uint8_t* buf, uint32_t* out_len) {  
  *out_len = put_str(buf, "; Log RP2040_CW_Beacon\r\n");
}  

