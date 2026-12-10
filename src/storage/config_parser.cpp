// ============================================================================  
// config_parser.cpp — парсеры SET.TXT / TX.TXT, генераторы по умолчанию  
// ============================================================================  
  
#include "config_parser.h"  
#include "../diagnostics.h"  
#include "../modes/mode_iface.h"   // MODE_JTTY/RTTY/RSID  
#include "../config.h"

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
  
    char tmp[64];  
    uint32_t n = e - v;  
    if (n >= sizeof(tmp)) n = sizeof(tmp) - 1;  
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
  hw->pin_led        = 25;          // WS2812 на RP2040-Zero — отдельно  
  for (int i = 0; i < 4; i++) hw->subband_pins[i] = 6 + i;  
  hw->vfo_backend    = 0;           // AUTO  
  hw->si5351_clk_out = 0;  
  hw->debug_flag     = true;  
  hw->led_enable     = true;  
  hw->xosc_corr_ppb  = 0;  
  hw->clim_sample_min = 10;  
  hw->log_format      = 0;          // CSV    
  hw->report_thr_x10  = 0;          // 0.0 °C — порог эпизодов авто-отчёта    

  tx->callsign = "NOCALL";  
  tx->qth      = "XX00XX";  
  memset(tx->tasks, 0, sizeof(tx->tasks));  
}  
  
// ----------------------------------------------------------------------------  
// Парсер SET.TXT  
// ----------------------------------------------------------------------------  
bool cfg_parse_set(const uint8_t* data, uint32_t len, HwConfig* hw) {  
  const char* t = (const char*)data;  
  String s;  
  
  if (find_tag(t, len, "PIN_FREQ_OUT", &s)) hw->pin_freq_out = parse_pin(s, hw->pin_freq_out);  
  if (find_tag(t, len, "PIN_AMP_ACT",  &s)) hw->pin_amp_act  = parse_pin(s, hw->pin_amp_act);  
  if (find_tag(t, len, "PIN_PWR_SI",   &s)) hw->pin_pwr_si   = parse_pin(s, hw->pin_pwr_si);  
  if (find_tag(t, len, "PIN_PWR_DS",   &s)) hw->pin_pwr_ds   = parse_pin(s, hw->pin_pwr_ds);  
  if (find_tag(t, len, "PIN_PWR_BM",   &s)) hw->pin_pwr_bm   = parse_pin(s, hw->pin_pwr_bm);  
  if (find_tag(t, len, "PIN_LED",      &s)) hw->pin_led      = parse_pin(s, hw->pin_led);  
  
  for (int i = 0; i < 4; i++) {  
    char tag[20]; snprintf(tag, sizeof(tag), "PIN_SUBBAND_%d", i + 1);  
    if (find_tag(t, len, tag, &s)) hw->subband_pins[i] = parse_pin(s, hw->subband_pins[i]);  
  }  
  
  if (find_tag(t, len, "VFO", &s)) {  
    if      (s.equalsIgnoreCase("DDS"))    hw->vfo_backend = 1;  
    else if (s.equalsIgnoreCase("SI5351")) hw->vfo_backend = 2;  
    else                                   hw->vfo_backend = 0; // AUTO  
  }  
  if (find_tag(t, len, "SI5351_CLK_OUT", &s))  
    hw->si5351_clk_out = (uint8_t)constrain(s.toInt(), 0, 2);  
  if (find_tag(t, len, "SCAN_EXCLUDE", &s)) hw->scan_exclude = s;  
  if (find_tag(t, len, "DEBUG", &s))        hw->debug_flag = (s.toInt() != 0);  
  if (find_tag(t, len, "LED_ENABLE", &s))   hw->led_enable = (s.toInt() != 0);  
  if (find_tag(t, len, "XOSC_PPB", &s))  
    hw->xosc_corr_ppb = constrain(s.toInt(), -100000, 100000);  
  if (find_tag(t, len, "CLIM_SAMPLE_MIN", &s))  
    hw->clim_sample_min = (uint8_t)constrain(s.toInt(), 1, 60);  
  if (find_tag(t, len, "LOG_FORMAT", &s))    
    hw->log_format = (uint8_t)constrain(s.toInt(), 0, 1);   // 0=CSV 1=таблица    
  if (find_tag(t, len, "REPORT_THR", &s))    
    hw->report_thr_x10 = (int16_t)constrain(s.toInt(), -500, 500); // x10 °C    
    
  return true;    
}  
  
// ----------------------------------------------------------------------------  
// Парсер TX.TXT  
// Формат задачи: [TASK_XX]=МОДА,ДНИ,СТАРТ,СТОП,ИНТЕРВАЛ,ЧАСТОТА[,ПАРАМ]    
//   МОДА      — JTTY | RTTY | RSID    
//   ПАРАМ     — опционально: для RSID — код моды (напр. 39 = RTTY-45)    
//   ДНИ       — 1,3,5 или DAILY  
//   СТАРТ/СТОП— ЧЧ:ММ (окно включительно)  
//   ИНТЕРВАЛ  — минуты, 0 = разовая  
//   ЧАСТОТА   — Гц  
// ----------------------------------------------------------------------------  
bool cfg_parse_tx(const uint8_t* data, uint32_t len, TxConfig* tx) {    
  const char* t = (const char*)data;    
  String s;    
    
  memset(tx->tasks, 0, sizeof(tx->tasks));   // удалённые из файла задачи не должны жить  
    
  if (find_tag(t, len, "CALL", &s)) tx->callsign = s;    
  if (find_tag(t, len, "QTH",  &s)) tx->qth      = s;  
  
  for (int i = 0; i < MAX_SCHEDULE_TASKS; i++) {  
    char tag[16]; snprintf(tag, sizeof(tag), "TASK_%02d", i);  
    if (!find_tag(t, len, tag, &s)) continue;  
  
    // Разбор полей через запятую (6 обязательных + 1 опциональный)    
    String f[7]; int nf = 0, from = 0;    
    while (from <= (int)s.length() && nf < 7) {    
      int c = s.indexOf(',', from);    
      f[nf++] = (c < 0) ? s.substring(from) : s.substring(from, c);    
      if (c < 0) break;    
      from = c + 1;    
    }    
    if (nf < 6) continue;    
    
    TaskItem* it = &tx->tasks[i];    
    it->active = true;    
    
    // Мода по имени; неизвестная — задача пропускается    
    if      (f[0].equalsIgnoreCase("JTTY")) it->mode = MODE_JTTY;    
    else if (f[0].equalsIgnoreCase("RTTY")) it->mode = MODE_RTTY;    
    else if (f[0].equalsIgnoreCase("RSID")) it->mode = MODE_RSID;    
    else continue;    
    
    it->days   = parse_days(f[1]);    
    parse_hm(f[2], &it->start_hour, &it->start_min);    
    parse_hm(f[3], &it->end_hour,   &it->end_min);    
    it->interval_min = (uint16_t)constrain(f[4].toInt(), 0, 1440);    
    it->freq_hz      = (uint32_t)f[5].toInt();    
    it->param        = (nf > 6) ? (uint16_t)f[6].toInt() : 0;  // код RSID и пр.    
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
    "; RP2040_Climate_Beacon — железные настройки\r\n"  
    "[PIN_FREQ_OUT]=3\r\n"  
    "[PIN_AMP_ACT]=2\r\n"  
    "[PIN_PWR_SI]=-1\r\n"  
    "[PIN_PWR_DS]=-1\r\n"  
    "[PIN_PWR_BM]=-1\r\n"  
    "[PIN_LED]=25\r\n"  
    "[PIN_SUBBAND_1]=6\r\n[PIN_SUBBAND_2]=7\r\n"  
    "[PIN_SUBBAND_3]=8\r\n[PIN_SUBBAND_4]=9\r\n"  
    "[VFO]=AUTO\r\n"  
    "[SI5351_CLK_OUT]=0\r\n"  
    "[SCAN_EXCLUDE]=\r\n"  
    "[DEBUG]=1\r\n"  
    "[LED_ENABLE]=1\r\n"  
    "[XOSC_PPB]=0\r\n"  
    "[CLIM_SAMPLE_MIN]=10\r\n"    
    "[LOG_FORMAT]=0\r\n"            // 0=CSV, 1=таблица    
    "[REPORT_THR]=0\r\n");          // порог эпизодов авто-отчёта, x10 °C    
}  
  
void fm_default_tx_txt(uint8_t* buf, uint32_t* out_len) {  
  *out_len = put_str(buf,  
    "; Расписание передач\r\n"  
    "; [TASK_XX]=МОДА,ДНИ,СТАРТ,СТОП,ИНТЕРВАЛ_МИН,ЧАСТОТА_ГЦ[,ПАРАМ]\r\n"    
    "; МОДА: JTTY | RTTY | RSID(код в ПАРАМ, напр. 39=RTTY-45)\r\n"    
    "[CALL]=N0CALL\r\n"    
    "[QTH]=XX00XX\r\n"    
    "[TASK_00]=JTTY,DAILY,00:00,23:59,60,3600000\r\n");
}  
  
void fm_default_readme_txt(uint8_t* buf, uint32_t* out_len) {    
  static const char kReadme[] =    
    "RP2040_Climate_Beacon — метео-маяк JTTY\r\n"    
    "=======================================\r\n"    
    "SET.TXT  — железные настройки (пины, VFO, отладка)\r\n"    
    "TX.TXT   — расписание передач и позывной\r\n"    
    "DEVICES.TBL — таблица найденных устройств (не редактировать)\r\n"    
    "LOG.TXT  — суточный климат-отчёт\r\n"    
    "SHEM.GIF — схема подключения\r\n"    
    "\r\n"    
    "После правки SET.TXT/TX.TXT сохраните файл и дождитесь\r\n"    
    "применения конфигурации (~1 с). Передача прерывается.\r\n";    
  *out_len = sizeof(kReadme) - 1;    
  if (buf) memcpy(buf, kReadme, *out_len);   // NULL → только длина    
}  
  
void fm_default_devices(uint8_t* buf, uint32_t* out_len) {  
  memset(buf, 0, 64);           // пустая таблица → board_init сделает скан  
  *out_len = 64;  
}  
  
void fm_default_log(uint8_t* buf, uint32_t* out_len) {  
  *out_len = put_str(buf, "; Climate log RP2040_Climate_Beacon\r\n");  
}  

// Read-only источник README.TXT для msc_read_cb (file_manager.cpp).  
// Генерация одноразовая — дальше живёт в статическом буфере.  
const uint8_t* fm_readme_data(uint32_t* len) {  
  static uint8_t  s_readme[10 * 512];   // = FM_README max_size  
  static uint32_t s_len = 0;  
  if (!s_len) fm_default_readme_txt(s_readme, &s_len);  
  *len = s_len;  
  return s_readme;  
}  
