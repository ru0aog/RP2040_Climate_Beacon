// ============================================================================
// src/trx/template.cpp — реализация подстановки макросов шаблона сообщения
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "template.h"  
#include "../config.h"  
#include "../rtc.h"  
#include "../storage/config_parser.h"   // tx_cfg  
#include "../modes/mode_iface.h"        // mode_by_id, ModeDesc
#include "../sensors/sensors.h"         // sensors_temp_x10 (DS18B20 -> DS3231)
#include "../gps/gps.h"                 // gps_coords_str, gps_locator_str
#include "../diagnostics.h"             // diag_event (предупреждения)  
  
extern uint32_t g_tx_seq;               // счётчик успешных TX (RP2040_CW_Beacon.cpp)  
extern bool     debug_flag;             // [DEBUG] из SET.TXT

// ----------------------------------------------------------------------------  
// Имена макросов  
// ----------------------------------------------------------------------------  
static const char* const kNames[] = {  
  "CALL","LOC","FREQ","MODE","WPM","SEQ","TIME","DATE","UP","TEMP","BAT","GPS","GLOC","GPSLOC"  
};  
enum { M_CALL, M_LOC, M_FREQ, M_MODE, M_WPM, M_SEQ,  
       M_TIME, M_DATE, M_UP, M_TEMP, M_BAT, M_GPS, M_GLOC, M_GPSLOC, M_COUNT };  
  
// Зарезервированные под этап 2 — литерал + отдельная диагностика  
static const char* const kReserved[] = { "RSID", "CAR", "PAUSE", "REP" };  
  
// ----------------------------------------------------------------------------  
// Writer: посимвольная запись с подсчётом полной длины  
// ----------------------------------------------------------------------------  
typedef struct {  
  char*    out;  
  uint16_t size;  
  uint16_t len;        // полная требуемая длина (может превышать size)  
} TplW;  
  
static void tw_putc(TplW* w, char c) {  
  if (w->len + 1 < w->size) w->out[w->len] = c;   // место под NUL  
  w->len++;  
}  
  
static void tw_puts(TplW* w, const char* s) {  
  while (*s) tw_putc(w, *s++);  
}  
  
static void tw_u32(TplW* w, uint32_t v) {  
  char b[11]; uint8_t i = 0;  
  do { b[i++] = '0' + (v % 10); v /= 10; } while (v);  
  while (i) tw_putc(w, b[--i]);  
}  
  
// ----------------------------------------------------------------------------  
// Значения макросов  
// ----------------------------------------------------------------------------  
static void tpl_emit(TplW* w, uint8_t mid, const TxTplCtx* ctx) {  
  char b[24];  
  switch (mid) {  
    case M_CALL: tw_puts(w, tx_cfg.callsign.c_str()); break;  
    case M_LOC:
      tw_puts(w, gps_has_fix() ? gps_locator_str() : tx_cfg.qth.c_str());
      break;
    case M_FREQ: tw_u32(w, ctx->freq_hz);             break;  
    case M_MODE: {    
      const Mode* m = mode_by_id(ctx->mode_id);    
      // имён у Mode нет — короткие литералы по id (порядок = enum ModeId)    
      static const char* const mn[] = {"JTTY","RTTY","RSID","CW","SEQ","HELL","WHELL",
                                       "AX25","OLIVIA","CONTESTIA","MFSK16","THOR",
                                       "THOR8","DOMINOEX","FSQ","IFKP"};
      tw_puts(w, (ctx->mode_id < MODE_COUNT) ? mn[ctx->mode_id] : "?");    

      (void)m;    
      break;    
    }
    case M_WPM:  tw_u32(w, ctx->wpm);                 break;  
    case M_SEQ:  tw_u32(w, g_tx_seq + 1);             break; // номер ЭТОЙ передачи  
    case M_UP:   tw_u32(w, millis() / 1000);          break;  
    case M_TEMP: {  
      int16_t t = sensors_temp_x10();  
      if (t == INT16_MIN) { tw_puts(w, "NA"); break; }  
      snprintf(b, sizeof(b), "%d.%d", t / 10, abs(t % 10));  
      tw_puts(w, b);  
      break;  
    }  
    case M_BAT:  tw_puts(w, "NA");                    break; // ADC нет  
    case M_GPS:  tw_puts(w, gps_coords_str());        break; // координаты по GPS
    case M_GLOC:
    case M_GPSLOC: tw_puts(w, gps_locator_str());     break; // QTH-локатор по GPS
    case M_TIME:  
    case M_DATE: {  
      uint16_t y; uint8_t mo, d, h, mi, s, wd;  
      if (!rtc_get_datetime(&y, &mo, &d, &h, &mi, &s, &wd)) {  
        tw_puts(w, "NA"); break;  
      }  
      if (mid == M_TIME)  
        snprintf(b, sizeof(b), "%02u:%02u:%02u", h, mi, s);  
      else  
        snprintf(b, sizeof(b), "%04u-%02u-%02u", y, mo, d);  
      tw_puts(w, b);  
      break;  
    }  
    default: break;  
  }  
}  
  
// ----------------------------------------------------------------------------  
// Разбор  
// ----------------------------------------------------------------------------  
static int8_t tpl_find(const char* name, uint8_t nlen) {  
  for (uint8_t i = 0; i < M_COUNT; i++) {  
    const char* k = kNames[i];  
    uint8_t j = 0;  
    while (j < nlen && k[j] &&  
           toupper((uint8_t)name[j]) == (uint8_t)k[j]) j++;  
    if (j == nlen && k[j] == 0) return (int8_t)i;  
  }  
  return -1;  
}  
  
static bool tpl_reserved(const char* name, uint8_t nlen) {    
  // имя макроса — до '=' (параметр этапа 2 игнорируем при сравнении)    
  uint8_t nl = 0;    
  while (nl < nlen && name[nl] != '=') nl++;    
  for (uint8_t i = 0; i < sizeof(kReserved)/sizeof(kReserved[0]); i++) {    
    const char* k = kReserved[i];    
    uint8_t j = 0;    
    while (j < nl && k[j] &&    
           toupper((uint8_t)name[j]) == (uint8_t)k[j]) j++;    
    if (j == nl && k[j] == 0) return true;    
  }    
  return false;    
}
  
uint16_t tx_tpl_expand(const char* tpl, char* out, uint16_t out_size,  
                       const TxTplCtx* ctx) {  
  TplW w = { out, out_size, 0 };  
  if (!tpl || !out || !out_size) return 0;  
  
  static bool s_warn_unknown = false, s_warn_resv = false;  
  
  for (const char* p = tpl; *p; ) {  
    if (p[0] == '{' && p[1] == '{') { tw_putc(&w, '{'); p += 2; continue; }  
    if (p[0] == '}' && p[1] == '}') { tw_putc(&w, '}'); p += 2; continue; }  
  
    if (*p == '{') {
      const char* e = strchr(p + 1, '}');
      if (e) {
        uint8_t nl = (uint8_t)(e - p - 1);
        int8_t id = tpl_find(p + 1, nl);
        if (id >= 0) {
          tpl_emit(&w, (uint8_t)id, ctx);
        } else {
          // литералом + диагностика (однократно, чтобы не спамить)
          for (const char* q = p; q <= e; q++) tw_putc(&w, *q);
          if (tpl_reserved(p + 1, nl)) {
            // Штатный путь этапа 2 — макрос дойдёт до секвенсора как литерал.
            // Диагностика только в отладочном режиме.
            if (!s_warn_resv && debug_flag) {
              s_warn_resv = true;
              Serial.printf("[TPL] макрос передан секвенсору: %.*s\n",
                            (int)nl, p + 1);
            }
          } else if (!s_warn_unknown) {
            s_warn_unknown = true;
            Serial.printf("[TPL] неизвестный макрос: %.*s\n", (int)nl, p + 1);
          }
        }
        p = e + 1;
        continue;  
      }  
      // незакрытая '{' — литерал  
    }  
    tw_putc(&w, *p++);  
  }  
  
  if (w.len < w.size) out[w.len] = 0;  
  else                out[w.size - 1] = 0;  
  return w.len;  
}
