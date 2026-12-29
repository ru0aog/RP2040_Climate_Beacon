// ============================================================================
// src/trx/tx_seq.cpp — реализация парсера сегментов, управления RSID/CAR/PAUSE
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "tx_seq.h"
#include "../config.h"
#include "../diagnostics.h"
#include "../beacon_state.h"
#include "../vfo/vfo.h"
#include "../modes/cw.h"
#include "../modes/rtty.h"
#include "../modes/jtty.h"
#include "../modes/rsid.h"
#include "../modes/hell.h"         // hell_load_message — Feld Hell
#include "../modes/whell.h"        // whell_load_message — waterfall text
#include "../modes/ax25.h"         // ax25_load_message, ax25_prepare_frequencies
#include "../modes/olivia.h"
#include "../modes/contestia.h"
#include "../modes/mfsk16.h"
#include "../modes/thor.h"
#include "../modes/dominoex.h"
#include "../modes/fsq.h"
#include "../modes/ifkp.h"
#include "../modes/navtex.h"
#include "../modes/qrss.h"
#include "../modes/ft8.h"
#include "../modes/psk31.h"
#include "../modes/wspr.h"
#include "../modes/sstv.h"
#include "../storage/config_parser.h"  // hw_cfg.ax25_invert
#include "../led.h"                // led_tx — TX-индикатор на [PIN_LED]

// ----------------------------------------------------------------------------  
// Типы сегментов  
// ----------------------------------------------------------------------------  
enum SegType : uint8_t { SEG_TEXT = 0, SEG_RSID, SEG_CAR, SEG_PAUSE };  
  
struct Seg {  
  SegType  type;  
  uint16_t arg;        // RSID: код (12 бит); CAR/PAUSE: секунды
  uint16_t text_off;   // SEG_TEXT: смещение в s_text  
  uint16_t text_len;   // SEG_TEXT: длина  
};  
  
// ----------------------------------------------------------------------------  
// Лимиты  
// ----------------------------------------------------------------------------  
#define SEQ_MAX_SEG   16
#define SEQ_MAX_TEXT  1024
#define SEQ_CAR_MIN   1
#define SEQ_CAR_MAX   60
#define SEQ_PAUSE_MIN 1
#define SEQ_PAUSE_MAX 600
#define SEQ_REP_MIN   1
#define SEQ_REP_MAX   10

// ----------------------------------------------------------------------------  
// Состояние  
// ----------------------------------------------------------------------------  
static Seg      s_seg[SEQ_MAX_SEG];  
static uint8_t  s_nseg      = 0;  
static int8_t   s_cur       = -1;      // -1 = не стартовали  
static uint8_t  s_rep_left  = 1;       // сколько прогонов осталось (включая текущий)  
static int64_t  s_seg_end_us = 0;      // дедлайн CAR/PAUSE  
static const Mode* s_sub    = nullptr; // активная под-мода (TEXT/RSID)  
  
static char     s_text[SEQ_MAX_TEXT];  // копия шаблона (encode кладёт сюда)  
static uint32_t s_freq_hz   = 0;  
static uint8_t  s_wpm       = 20;  
static uint8_t  s_param     = 0;       // fallback кода RSID (param задачи)  
static uint8_t  s_text_mode = MODE_CW; // мода текстовых сегментов = мода задачи    
static uint16_t s_rtty_baud_x100 = 0;  // RTTY baud x100 из задачи (0 = дефолт)  
static int16_t  s_rtty_shift_hz  = 0;  // RTTY shift, Гц; <0 = инверсия  
static uint32_t s_submode        = 0;  // подрежим многоскоростных мод (8250, 22, 45 и т. д.)
    
void tx_seq_set_ctx(uint32_t freq_hz, uint8_t wpm, uint8_t param, uint8_t mode_id,    
                    uint16_t rtty_baud_x100, int16_t rtty_shift_hz, uint32_t submode) {      
  s_freq_hz   = freq_hz;      
  s_wpm       = wpm;      
  s_param     = param;      
  s_text_mode = mode_id;      
  s_rtty_baud_x100 = rtty_baud_x100;    
  s_rtty_shift_hz  = rtty_shift_hz;    
  s_submode        = submode;
}  
  
// Геттеры для телеметрии [ST] (gui_status_poll): частота и имя активной моды.  
uint32_t tx_seq_freq_hz(void) { return s_freq_hz; }  
  
const char* tx_seq_mode_name(void) {    
  // ModeDesc не хранит имя — таблица по ModeId (порядок = enum в mode_iface.h)    
  static const char* kNames[MODE_COUNT] = {    
    "JTTY", "RTTY", "RSID", "CW", "SEQ", "HELL", "WHELL", "AX25",
    "OLIVIA", "CONTESTIA", "MFSK", "THOR", "NAVTEX",
    "DOMINOEX", "FSQ", "IFKP", "WSPR", "QRSS", "FT8", "PSK31", "SSTV"
  };
  return (s_text_mode < MODE_COUNT) ? kNames[s_text_mode] : "?";    
}

void tx_seq_status_lines(bool active_tx, char* line0, size_t len0, char* line1, size_t len1) {
  if (!line0 || len0 == 0 || !line1 || len1 == 0) return;

  // 4-символьные коды мод (порядок = enum ModeId в mode_iface.h)
  static const char* kMode4[MODE_COUNT] = {
    "JTTY", "RTTY", "RSID", "CW  ", "SEQ ", "HELL", "WHEL", "AX25",
    "OLIV", "CONT", "MFSK", "THOR", "NVTX", "DOMN", "FSQ ", "IFKP",
    "WSPR", "QRSS", "FT8 ", "PSK ", "SSTV"
  };

  const char* m4 = (s_text_mode < MODE_COUNT) ? kMode4[s_text_mode] : "----";
  uint16_t rsid_active = s_param;

  if (active_tx && s_cur >= 0 && s_cur < s_nseg) {
    const Seg* sg = &s_seg[s_cur];
    if (sg->type == SEG_CAR)   m4 = "CAR ";
    if (sg->type == SEG_PAUSE) m4 = "PAUS";
    if (sg->type == SEG_RSID)  { m4 = "RSID"; rsid_active = sg->arg; }
  }

  // Частота в формате "MM.KKK.HHH" (ровно 10 символов, выравнивание вправо пробелом)
  uint32_t mhz = s_freq_hz / 1000000UL;
  uint32_t khz = (s_freq_hz / 1000UL) % 1000UL;
  uint32_t hz  = s_freq_hz % 1000UL;
  char fbuf[16];
  snprintf(fbuf, sizeof(fbuf), "%2lu.%03lu.%03lu",
           (unsigned long)mhz, (unsigned long)khz, (unsigned long)hz);

  // Строка 0: " TX" / "OFF" (3 симв.) + " " + МОДА (4 симв.) + " " + ЧАСТОТА (10 симв.) = 19 симв.
  snprintf(line0, len0, "%s %s %s", active_tx ? " TX" : "OFF", m4, fbuf);

  // Строка 1: параметры моды (до 21 символа)
  if (strcmp(m4, "CAR ") == 0) {
    snprintf(line1, len1, "Carrier tone");
    return;
  }
  if (strcmp(m4, "PAUS") == 0) {
    snprintf(line1, len1, "Pause / TX standby");
    return;
  }
  if (strcmp(m4, "RSID") == 0) {
    snprintf(line1, len1, "RSID Code #%u", (unsigned)rsid_active);
    return;
  }

  switch (s_text_mode) {
    case MODE_CW:
      snprintf(line1, len1, "Speed: %u WPM", (unsigned)s_wpm);
      break;
    case MODE_RTTY: {
      uint16_t bx = s_rtty_baud_x100 ? s_rtty_baud_x100 : 4545u;
      int16_t sh  = s_rtty_shift_hz  ? s_rtty_shift_hz  : 170;
      if (bx % 100u != 0)
        snprintf(line1, len1, "%u.%02u bd  %d Hz", (unsigned)(bx / 100u), (unsigned)(bx % 100u), (int)sh);
      else
        snprintf(line1, len1, "%u bd  %d Hz", (unsigned)(bx / 100u), (int)sh);
      break;
    }
    case MODE_OLIVIA:
    case MODE_CONTESTIA: {
      uint32_t sub = s_submode ? s_submode : 80250UL;
      uint32_t tn  = sub / 10000UL;
      uint32_t bw  = sub % 10000UL;
      snprintf(line1, len1, "%lu tones / %lu Hz", (unsigned long)tn, (unsigned long)bw);
      break;
    }
    case MODE_THOR: {
      uint32_t sub = s_submode ? s_submode : 11UL;
      snprintf(line1, len1, "THOR %lu (18 tones)", (unsigned long)sub);
      break;
    }
    case MODE_DOMINOEX: {
      uint32_t sub = s_submode ? s_submode : 8UL;
      snprintf(line1, len1, "DominoEX %lu (18t)", (unsigned long)sub);
      break;
    }
    case MODE_FSQ: {
      uint32_t sub = s_submode ? s_submode : 45UL;
      snprintf(line1, len1, "FSQ-%lu.%lu (33 tones)",
               (unsigned long)(sub / 10UL), (unsigned long)(sub % 10UL));
      break;
    }
    case MODE_IFKP: {
      uint32_t sub = s_submode ? s_submode : 20UL;
      snprintf(line1, len1, "IFKP %lu.%lu (33 tones)",
               (unsigned long)(sub / 10UL), (unsigned long)(sub % 10UL));
      break;
    }
    case MODE_AX25:
      snprintf(line1, len1, "300bd AFSK 200Hz");
      break;
    case MODE_MFSK16: {
      uint32_t sub = s_submode ? s_submode : 16UL;
      uint8_t nt = (sub == 4UL || sub == 8UL) ? 32 : (sub == 31UL) ? 8 : 16;
      snprintf(line1, len1, "MFSK-%lu (%u tones)", (unsigned long)sub, (unsigned)nt);
      break;
    }
    case MODE_JTTY:
      snprintf(line1, len1, "4-FSK JT mode");
      break;
    case MODE_HELL:
      snprintf(line1, len1, "Feld Hell 122.5 bd");
      break;
    case MODE_WHELL: {
      uint8_t  fid  = (uint8_t)(s_submode / 100000UL);
      uint16_t step = (uint16_t)((s_submode / 100UL) % 1000UL);
      uint16_t pms  = (uint16_t)(s_submode % 100UL);
      if (!step) step = 50;
      if (!pms)  pms  = 50;
      snprintf(line1, len1, "WHELL %s %uHz %ums", fid ? "16x24" : "7x14", (unsigned)step, (unsigned)pms);
      break;
    }
    case MODE_NAVTEX:
      snprintf(line1, len1, "NAVTEX 100bd FEC");
      break;
    case MODE_WSPR:
      snprintf(line1, len1, "WSPR-2 4-FSK %ludBm", (unsigned long)(s_submode ? s_submode : 20UL));
      break;
    case MODE_QRSS:
      snprintf(line1, len1, "%s dot=%lus",
               (s_submode >= 200UL) ? "FSKCW" : (s_submode >= 100UL) ? "DFCW" : "QRSS",
               (unsigned long)((s_submode % 100UL) ? (s_submode % 100UL) : 3UL));
      break;
    case MODE_FT8:
      snprintf(line1, len1, "%s digital mode",
               (s_submode == 4UL) ? "FT4 (4-FSK)" : (s_submode == 10UL) ? "JS8" : "FT8 (8-FSK)");
      break;
    case MODE_PSK31:
      snprintf(line1, len1, "BPSK%lu Varicode", (unsigned long)(s_submode ? s_submode : 31UL));
      break;
    case MODE_SSTV:
      snprintf(line1, len1, "SSTV mode #%lu", (unsigned long)(s_submode ? s_submode : 36UL));
      break;
    default:
      snprintf(line1, len1, "Ready");
      break;
  }
}
  
// ----------------------------------------------------------------------------  
// Код RSID по умолчанию для моды задачи.  
// Таблица fldigi: RTTY45=39, RTTY50=37. CW/JTTY — сверить с референсом,  
// пока 0 = «нет кода» → ошибка парсинга для {RSID} без номера.  
// ----------------------------------------------------------------------------  
static uint16_t rsid_code_for_mode(uint8_t mode_id) {  
  switch (mode_id) {  
    case MODE_RTTY:
      return (s_rtty_baud_x100 == 5000u) ? 40 :
             (s_rtty_baud_x100 == 7500u) ? 41 : RSID_RTTY_45; // 39
    case MODE_CW:   return RSID_CW;        // 26
    case MODE_HELL: return RSID_FELD_HELL; // 104
    case MODE_SSTV: return 81;              // RSID_SSTV
    case MODE_AX25: return (s_submode == 1200UL) ? 36 : 35; // PACKET_300=35, PACKET_1200=36
    case MODE_PSK31:
      return (s_submode == 63UL)   ? 2   : (s_submode == 125UL)  ? 4   :
             (s_submode == 250UL)  ? 126 : (s_submode == 500UL)  ? 173 :
             (s_submode == 1000UL) ? 570 : 1; // BPSK31=1 по умолч.
    case MODE_OLIVIA:
      return (s_submode == 40125UL)  ? 203 : (s_submode == 40250UL)  ? 75 :
             (s_submode == 80500UL)  ? 72  : (s_submode == 160500UL) ? 70 :
             (s_submode == 161000UL) ? 73  : (s_submode == 321000UL) ? 71 : 69; // 8/250
    case MODE_CONTESTIA:
      return (s_submode == 40125UL)  ? 204 : (s_submode == 40250UL)  ? 55 :
             (s_submode == 80500UL)  ? 52  : (s_submode == 160500UL) ? 50 :
             (s_submode == 161000UL) ? 53  : (s_submode == 321000UL) ? 51 : 49; // 8/250
    case MODE_MFSK16:
      return (s_submode == 4UL)  ? 0   : (s_submode == 8UL)   ? 60  :
             (s_submode == 11UL) ? 148 : (s_submode == 22UL)  ? 152 :
             (s_submode == 31UL) ? 687 : (s_submode == 32UL)  ? 147 :
             (s_submode == 64UL) ? 620 : (s_submode == 128UL) ? 625 : 57; // MFSK-16 по умолч.
    case MODE_THOR:
      return (s_submode == 2UL)   ? 693 : (s_submode == 4UL)   ? 136 :
             (s_submode == 5UL)   ? 139 : (s_submode == 8UL)   ? 137 :
             (s_submode == 16UL)  ? 138 : (s_submode == 22UL)  ? 145 :
             (s_submode == 25UL)  ? 639 : (s_submode == 50UL)  ? 649 :
             (s_submode == 52UL)  ? 653 : (s_submode == 100UL) ? 658 : 143; // THOR 11 по умолч.
    case MODE_DOMINOEX:
      return (s_submode == 4UL)  ? 84 : (s_submode == 5UL)  ? 85 :
             (s_submode == 11UL) ? 87 : (s_submode == 16UL) ? 88 :
             (s_submode == 22UL) ? 90 : 86; // DominoEX 8 по умолч.
    case MODE_IFKP:     return 1171;        // RSID_IFKP (второй набор — ESCAPE)
    default:            return 0;  
  }  
}
  
// ----------------------------------------------------------------------------  
// Парсер  
// ----------------------------------------------------------------------------  
  
// Регистронезависимое сравнение начала макроса: p="{RSID", name="RSID"  
// Возвращает длину имени при совпадении, 0 иначе.  
static uint8_t mac_name(const char* p, const char* name) {    
  uint8_t i = 0;    
  while (name[i]) {    
    char a = p[i], b = name[i];    
    if (a >= 'a' && a <= 'z') a -= 32;    
    if (a != b) return 0;    
    i++;    
  }    
  // После имени обязан идти '=' или '}' — иначе это не макрос,    
  // а слово в тексте ({CAREFUL} ≠ {CAR}).    
  if (p[i] != '=' && p[i] != '}') return 0;    
  return i;    
}    
  
// Разбор "=N}" после имени макроса. *val — результат, *end — за '}'.  
// has_arg: требовать '=' (CAR/PAUSE/REP) или допускать '}' сразу (RSID).  
static bool mac_arg(const char* p, bool need_arg, long* val, const char** end) {  
  if (*p == '}') {  
    if (need_arg) return false;  
    *val = -1; *end = p + 1; return true;      // {RSID} без номера  
  }  
  if (*p != '=') return false;  
  p++;  
  long v = 0; bool neg = false; uint8_t digs = 0;  
  if (*p == '-') { neg = true; p++; }  
  while (*p >= '0' && *p <= '9') { v = v * 10 + (*p - '0'); p++; digs++; }  
  if (digs == 0 || *p != '}') return false;  
  *val = neg ? -v : v; *end = p + 1; return true;  
}  
  
// encode(): msg — раскрытый tpl_expand текст с макросами этапа 2.  
// Возвращает число сегментов (не символов — SEQ-мода внутренняя).  
static uint16_t seq_encode(const char* msg, uint8_t* /*tones*/, uint16_t /*cap*/) {  
  s_nseg = 0; s_cur = -1; s_rep_left = 1; s_sub = nullptr;  
  
  size_t tl = strlen(msg);  
  if (tl >= SEQ_MAX_TEXT) tl = SEQ_MAX_TEXT - 1;  
  memcpy(s_text, msg, tl); s_text[tl] = 0;  
  
  const char* p = s_text;  
  uint16_t seg_start = 0;  
  bool have_text = false;  
  
  while (*p) {  
    if (*p == '{') {  
      uint8_t nl; long val; const char* end;  
  
      if ((nl = mac_name(p + 1, "RSID")) &&  
          mac_arg(p + 1 + nl, false, &val, &end)) {  
        // {RSID} → код по моде задачи; {RSID=N} → явный; fallback — param задачи  
        long code = (val >= 0) ? val : (long)rsid_code_for_mode(s_text_mode);    
        // s_param НЕ используем: у CW-задач param = WPM, уйдёт как код RSID     
        if (code <= 0 || code > 0x0FFF) {    // RSID-код — 12 бит  
          if (Serial)    
            Serial.printf("[SEQ] {RSID}: код %ld вне диапазона (мода %u) — пропущен\n",    
                          code, s_text_mode);      
          p = end; seg_start = (uint16_t)(p - s_text);   // макрос съеден, сегмента нет    
          continue;      
        }  
        if (Serial)  
          Serial.printf("[SEQ] RSID: code=%ld (%s)\n", code,  
                        (val >= 0) ? "макрос" : "дефолт по моде");  
        if (s_nseg >= SEQ_MAX_SEG) return 0;    
        Seg* s = &s_seg[s_nseg++];    
        s->type = SEG_RSID; s->arg = (uint16_t)code;
        s->text_off = 0; s->text_len = 0;  
        // Автопауза 2 с после RSID, чтобы приёмник успел переключить демодулятор
        if (s_nseg < SEQ_MAX_SEG && *end != 0) {
          Seg* sp = &s_seg[s_nseg++];
          sp->type = SEG_PAUSE; sp->arg = 1;    // пауза 1 сек
          sp->text_off = 0; sp->text_len = 0;
        }
        p = end; seg_start = (uint16_t)(p - s_text);  
        continue;  
      }  
      if ((nl = mac_name(p + 1, "CAR")) &&  
          mac_arg(p + 1 + nl, true, &val, &end)) {  
        if (val < SEQ_CAR_MIN) val = SEQ_CAR_MIN;  
        if (val > SEQ_CAR_MAX) val = SEQ_CAR_MAX;  
        if (s_nseg >= SEQ_MAX_SEG) return 0;  
        Seg* s = &s_seg[s_nseg++];  
        s->type = SEG_CAR; s->arg = (uint16_t)val;  
        s->text_off = 0; s->text_len = 0;  
        p = end; seg_start = (uint16_t)(p - s_text);  
        continue;  
      }  
      if ((nl = mac_name(p + 1, "PAUSE")) &&  
          mac_arg(p + 1 + nl, true, &val, &end)) {  
        if (val < SEQ_PAUSE_MIN) val = SEQ_PAUSE_MIN;  
        if (val > SEQ_PAUSE_MAX) val = SEQ_PAUSE_MAX;  
        if (s_nseg >= SEQ_MAX_SEG) return 0;  
        Seg* s = &s_seg[s_nseg++];  
        s->type = SEG_PAUSE; s->arg = (uint16_t)val;  
        s->text_off = 0; s->text_len = 0;  
        p = end; seg_start = (uint16_t)(p - s_text);  
        continue;  
      }  
      if ((nl = mac_name(p + 1, "REP")) &&  
          mac_arg(p + 1 + nl, true, &val, &end)) {  
        if (val < SEQ_REP_MIN) val = SEQ_REP_MIN;  
        if (val > SEQ_REP_MAX) val = SEQ_REP_MAX;  
        s_rep_left = (uint16_t)val;  
        p = end; seg_start = (uint16_t)(p - s_text);  
        continue;  
      }
      // Имя макроса совпало, но аргумент битый ({CAR=x}, {PAUSE=}, {REP=abc}):  
      // пропускаем макрос целиком — в эфир литералом не уходит.  
      const char* e2 = strchr(p + 1, '}');  
      if (e2 &&  
          (mac_name(p + 1, "RSID") || mac_name(p + 1, "CAR") ||  
           mac_name(p + 1, "PAUSE") || mac_name(p + 1, "REP"))) {  
        if (Serial)  
          Serial.printf("[SEQ] битый макрос пропущен: %.*s\n",  
                        (int)(e2 - p + 1), p);  
        p = e2 + 1;  
        seg_start = (uint16_t)(p - s_text);  
        continue;  
      }
      // Неизвестный '{' — литерал, идёт в текстовый сегмент  
    }  
    // Накопление текстового сегмента  
    if (!have_text || s_nseg == 0 || s_seg[s_nseg - 1].type != SEG_TEXT) {  
      if (s_nseg >= SEQ_MAX_SEG) return 0;  
      Seg* s = &s_seg[s_nseg++];  
      s->type = SEG_TEXT;  
      s->arg = 0;  
      s->text_off = seg_start;  
      s->text_len = 0;  
      have_text = true;  
    }  
    s_seg[s_nseg - 1].text_len++;  
    p++;  
    seg_start = (uint16_t)(p - s_text);  
  }  
  
  if (s_nseg == 0) {  
    Serial.println("[SEQ] пустая последовательность");  
    return 0;  
  }  
  return s_nseg;  
}  
  
// ----------------------------------------------------------------------------  
// Запуск сегмента: загрузка под-моды + пересборка grid под её ModeDesc.  
// Вызывается при поднятом ключе — vfo_key не трогаем (кроме PAUSE).  
// ----------------------------------------------------------------------------  
static bool seg_begin(uint8_t i) {  
  const Seg* sg = &s_seg[i];  
  s_sub = nullptr;  
  
  switch (sg->type) {  
    case SEG_TEXT: {
      led_tx(false);               // гасим пин: текстовая мода управляет им сама 
      char buf[SEQ_MAX_TEXT];  
      uint16_t n = sg->text_len;  
      if (n >= sizeof(buf)) n = sizeof(buf) - 1;  
      memcpy(buf, s_text + sg->text_off, n); buf[n] = 0;  
  
      bool ok = false;    
      switch (s_text_mode) {    
        case MODE_CW:   ok = cw_load_message(buf, s_wpm);   break;    
        case MODE_RTTY:  
          // Параметры задачи до load_message: desc (step/base_offset) и    
          // инверсия должны быть актуальны к моменту vfo_prepare_grid ниже.    
          rtty_set_params(s_rtty_baud_x100, s_rtty_shift_hz);  
          ok = rtty_load_message(buf, rtty_is_inverted());  
          break;    
        case MODE_JTTY: ok = jtty_load_message(buf);        break;
        case MODE_HELL: ok = hell_load_message(buf);        break;
        case MODE_WHELL:
          whell_set_submode(s_submode);
          ok = whell_load_message(buf);
          break;
        case MODE_AX25:      ax25_set_submode(s_submode);      ok = ax25_load_message(buf);      break;
        case MODE_OLIVIA:    olivia_set_submode(s_submode);    ok = olivia_load_message(buf);    break;
        case MODE_CONTESTIA: contestia_set_submode(s_submode); ok = contestia_load_message(buf); break;
        case MODE_MFSK16:
          mfsk16_set_submode(s_submode);
          ok = mfsk16_load_message(buf);
          break;
        case MODE_THOR:      thor_set_submode(s_submode);      ok = thor_load_message(buf);      break;
        case MODE_DOMINOEX:  dominoex_set_submode(s_submode);  ok = dominoex_load_message(buf);  break;
        case MODE_FSQ:       fsq_set_submode(s_submode);       ok = fsq_load_message(buf);       break;
        case MODE_IFKP:      ifkp_set_submode(s_submode);      ok = ifkp_load_message(buf);      break;
        case MODE_NAVTEX:   ok = navtex_load_message(buf);   break;
        case MODE_WSPR:     ok = wspr_load_message(nullptr, nullptr, (uint8_t)(s_submode ? s_submode : 20), false); break;
        case MODE_QRSS:     qrss_set_submode(s_submode); ok = qrss_load_message(buf); break;
        case MODE_FT8:      ft8_set_submode(s_submode);  ok = ft8_load_message(buf, false); break;
        case MODE_PSK31:    psk31_set_submode(s_submode);ok = psk31_load_message(buf); break;
        case MODE_SSTV:     sstv_set_submode(s_submode); ok = sstv_load_message(buf); break;
        default: break;    
      }
      if (!ok) {  
        if (Serial)  
          Serial.printf("[SEQ] загрузка текста (мода %u) не удалась\n", s_text_mode);
        return false;  
      }  
      s_sub = mode_by_id(s_text_mode);  
      // AX.25: сетка из 2 тонов с разносом 200 Гц вокруг центральной частоты.
      // Готовим через ax25_prepare_frequencies (mark = freq-100, space = freq+100),
      // а не через vfo_prepare_grid с d->step_mHz — иначе тон 0 встанет на freq,
      // а не на mark.
      if (s_text_mode == MODE_AX25) {
        ax25_prepare_frequencies(s_freq_hz, hw_cfg.ax25_invert);
      }
      break;  
    }  
  
    case SEG_RSID: {    
      const Mode* m = mode_rsid();    
      rsid_set_freq(s_freq_hz);
      if (!rsid_load_code(sg->arg)) return false;  
      const ModeDesc* d = m->desc();    
      // allow_snap=false: RSID-маркер обязан остаться на расчётной частоте —  
      // snap утащил бы его на чистый узел, и декодер промахнётся.  
      if (!vfo_prepare_grid((uint64_t)s_freq_hz * 1000ull + d->base_offset_mHz,    
                            d->step_mHz, d->ntones, false)) return false;    
      vfo_set_narrowband(d->narrowband);
      s_sub = m;    
      s_sub->start(time_us_64());    
      led_tx(true);                    // RSID-маркер — несущая есть  
      return true;    
    }
  
    case SEG_CAR: {  
      // Несущая: grid на 1 тон, ключ уже поднят — просто ждём.  
      // Для FSK-мод несущая на марке (верхний тон): mark = freq - base_offset.  
      // RTTY: base_offset=-85 Гц → марк на +85 Гц. CW: offset=0 — без изменений.  
      int64_t car_off = 0;  
      const Mode* tm = mode_by_id(s_text_mode);  
      if (tm) {  
        const ModeDesc* td = tm->desc();  
        if (td) car_off = -td->base_offset_mHz;  
      }  
      // allow_snap: для FSK-мод (car_off != 0) несущая обязана остаться    
      // точно на марке — snap утащил бы её с марка (наблюдалось -245 Гц).    
      // Для CW (и прочих OOK с car_off == 0) snap разрешён: несущая    
      // притягивается к тому же чистому узлу, что и текст, — тоны совпадают.    
      // AX.25: сетка из 2 тонов уже подготовлена ax25_prepare_frequencies();
      // vfo_prepare_grid(1 тон) её разрушит. Несущая = mark-тон, ключ уже поднят.
      if (s_text_mode != MODE_AX25) {
        if (!vfo_prepare_grid((uint64_t)s_freq_hz * 1000ull + car_off, 0, 1,    
                              car_off == 0))    
          return false;
      }
      s_seg_end_us = (int64_t)time_us_64() + (int64_t)sg->arg * 1000000LL;  
      led_tx(true);                    // несущая есть    
      return true;  
    }
  
    case SEG_PAUSE:  
      // Тишина: гасим ключ на время паузы, AMP остаётся HIGH.  
      vfo_key(false);
      led_tx(false);                   // TX-пин в тишину
      s_seg_end_us = (int64_t)time_us_64() + (int64_t)sg->arg * 1000000LL;  
      return true;  
  }  
  
  if (!s_sub) return false;  

  // Пересборка grid под дескриптор под-моды  
  const ModeDesc* d = s_sub->desc();  
  // AX.25: сетка уже подготовлена ax25_prepare_frequencies() в SEG_TEXT —
  // vfo_prepare_grid с d->step_mHz поставил бы тон 0 на freq_hz, а не на mark.
  if (s_text_mode != MODE_AX25) {
    if (!vfo_prepare_grid((uint64_t)s_freq_hz * 1000ull + d->base_offset_mHz,  
                        d->step_mHz, d->ntones)) {
      Serial.println("[SEQ] vfo_prepare_grid failed");  
      return false;  
    }
  }
  vfo_set_narrowband(d->narrowband);
  vfo_key(true);
  s_sub->start(time_us_64());  
  return true;  
}  
  
// Переход к следующему сегменту / следующему прогону REP.  
static bool seg_advance(void) {  
  for (;;) {  
    s_cur++;  
    if (s_cur >= s_nseg) {  
      if (--s_rep_left == 0) {
        s_cur = -1;
        return false;   // все прогоны отработаны  
      }
      s_cur = 0;  
    }  
    const Seg* sg = &s_seg[s_cur];  
  
    if (!seg_begin((uint8_t)s_cur)) {    
      diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);    
      s_rep_left = 0;          // финиш для is_finished(), иначе TX виснет  
      return false;    
    }    

    // Выход из PAUSE / переинициализации сетки — возвращаем несущую после seg_begin.  
    if (sg->type != SEG_PAUSE) vfo_key(true);  
    return true;
  }  
}  
  
// ----------------------------------------------------------------------------  
// Mode-интерфейс  
// ----------------------------------------------------------------------------  
static void seq_start(uint64_t /*t0_us*/) {  
  s_cur = -1;  
  s_sub = nullptr;  
  seg_advance();   // запуск первого сегмента  
}  
  
static bool seq_service(void) {  
  if (s_cur < 0 || s_rep_left == 0) return true;  
  const Seg* sg = &s_seg[s_cur];  
  
  if (sg->type == SEG_TEXT || sg->type == SEG_RSID) {  
    // Под-мода (текст или RSID-маркер): крутим service() до is_finished()  
    if (!s_sub) return false;  
    if (!s_sub->service()) return false;          // ошибка VFO → TX_ABORT снаружи  
    if (s_sub->is_finished()) seg_advance();  
    return true; 
  }  
  // CAR/PAUSE — ждём конца интервала  
  if ((int64_t)(time_us_64() - s_seg_end_us) >= 0) seg_advance();  
  return true;  
}  
  
static bool seq_finished(void) {  
  return s_rep_left == 0;  
}  
  
static void seq_abort(void) {  
  s_rep_left = 0;  
  s_cur = -1;  
  s_sub = nullptr;
  led_tx(false);                   // TX-пин в тишину при аварии
}  

// ----------------------------------------------------------------------------  
// Есть ли в тексте макросы этапа 2. Вызывается из st_tx_prepare ПОСЛЕ  
// tpl_expand — до выбора мода. Нестатическая: объявлена в tx_seq.h.  
// ----------------------------------------------------------------------------  
bool tx_seq_present(const char* text) {  
  for (const char* p = text; *p; p++) {  
    if (*p != '{') continue;  
    if (mac_name(p + 1, "RSID")  ||  
        mac_name(p + 1, "CAR")   ||  
        mac_name(p + 1, "PAUSE") ||  
        mac_name(p + 1, "REP"))  
      return true;  
  }  
  return false;  
}  

// Grid SEQ-задачи пересчитывается per-сегмент в seg_begin();  
// поля desc — заглушка для штатного vfo_prepare_grid в st_tx_prepare.  
// Порядок полей ModeDesc: {id, ntones, step_mHz, symbol_us, narrowband, max_msg_len, base_offset_mHz}
static const ModeDesc s_seq_desc = {  
  MODE_SEQ, 1, 0, 0, false, 63, 0
};  
  
static const Mode s_seq_mode = {  
  []() -> const ModeDesc* { return &s_seq_desc; },  
  seq_encode, seq_start, seq_service, seq_abort, seq_finished  
};  
  
const Mode* mode_seq(void) { return &s_seq_mode; }
