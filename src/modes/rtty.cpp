// ============================================================================  
// rtty.cpp — мода RTTY 45.45 бод / 170 Гц, ITA-2, контракт Mode  
// Посылка на символ: start(space,1бит) + 5 бит LSB-first + stop(mark,1.5бита).  
// Между посылками — mark (idle). Частота задачи = середина mark/space:  
// тон 0 = space (-85 Гц), тон 1 = mark (+85 Гц); invert меняет местами.  
// Длительности — в полубитах (11 мс): бит=2, стоп=3 (честные 1.5).  
// ============================================================================  
  
#include "mode_iface.h"  
#include "rtty.h"  
#include "../vfo/vfo_iface.h"  
#include "../vfo/vfo.h"  
#include "../diagnostics.h"  
#include "../beacon_state.h"  
  
extern void vfo_si5351_set_deadline(uint64_t t_boundary_us);  
  
// ----------------------------------------------------------------------------  
// Параметры мода  
// ----------------------------------------------------------------------------  
#define RTTY_NTONES      2  
#define RTTY_SHIFT_MHZ   170000ULL   // 170 Гц  
#define RTTY_HALF_US     11000UL     // полубит = 11 мс (бит 22 мс ≈ 45.45 бод)  
#define RTTY_SYMBOL_US   (2 * RTTY_HALF_US)   // номинал символа для ModeDesc  
#define RTTY_MAX_MSG     80  
#define RTTY_MAX_SYMS    (RTTY_MAX_MSG * 9)   // ~7.5 бита на символ + запас  
  
// Тоны: 0 = space, 1 = mark (до инверсии)  
#define RTTY_SPACE  0  
#define RTTY_MARK   1  
  
// ----------------------------------------------------------------------------  
// ITA-2: коды LTRS (индекс = 'A'..'Z')  
// ----------------------------------------------------------------------------  
static const uint8_t ita2_ltrs[26] = {  
   3, 25, 14,  9,  1, 13, 26, 20, 12, 11, 15, 18, 28,  
   6, 24, 22, 23, 10,  5, 16,  7, 30, 19, 29, 21, 17  
};  
// FIGS для тех же кодов (0 = нет FIGS-эквивалента → шлём LTRS)  
static const char ita2_figs[32] = {  
// 0    1    2    3    4    5    6    7  
   0,  '3',  0 , '-',  0 , '\'', ',', '7',  
   0,  '$',  0 ,  0 , '8',  0 ,  0 , '(',  
   0,  '+', ')', '2', '#', '6', '0', '1',  
   '9', '?', '&',  0 , '.', '/', '=',  0  
};  
#define ITA2_LTRS  0x1F  
#define ITA2_FIGS  0x1B  
#define ITA2_SPACE 0x04  
#define ITA2_CR    0x08  
#define ITA2_LF    0x02  
  
// ----------------------------------------------------------------------------  
// Состояние сеанса  
// ----------------------------------------------------------------------------  
static uint8_t  s_tones[RTTY_MAX_SYMS];   // индексы тонов (0/1)  
static uint8_t  s_dur[RTTY_MAX_SYMS];     // длительность в полубитах (2 или 3)  
static uint16_t s_total;  
static uint16_t s_pos;  
static uint64_t s_t_next;                 // время начала текущего символа  
static bool     s_finished;  
static bool     s_invert;  
  
// ----------------------------------------------------------------------------  
static const ModeDesc s_desc = {  
  .id              = MODE_RTTY,  
  .ntones          = RTTY_NTONES,  
  .step_mHz        = RTTY_SHIFT_MHZ,  
  .symbol_us       = RTTY_SYMBOL_US,  
  .narrowband      = true,  
  .max_msg_len     = RTTY_MAX_MSG,  
  .base_offset_mHz = -(int64_t)(RTTY_SHIFT_MHZ / 2),  // тон0 = -85 Гц от центра  
};  
  
static const ModeDesc* rtty_desc(void) { return &s_desc; }  
  
// ----------------------------------------------------------------------------  
// Кодирование: ASCII → ITA-2 → (тон, длительность)  
// ----------------------------------------------------------------------------  
static uint16_t rtty_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {  
  // s_dur заполняется параллельно; buf_size применим и к нему  
  uint16_t n = 0;  
  bool figs = false;                      // текущий регистр  
  
  // DIDLE: 8 бит mark в начале — даёт декодеру захват  
  for (int i = 0; i < 8 && n < buf_size; i++) { tones[n] = RTTY_MARK; s_dur[n] = 2; n++; }  
  
  for (const char* p = msg; *p && n + 8 < buf_size; p++) {  
    char c = *p;  
    uint8_t code; bool need_figs = false;  
  
    if (c >= 'a' && c <= 'z') c -= 32;  
    if (c >= 'A' && c <= 'Z')      code = ita2_ltrs[c - 'A'];  
    else if (c == ' ')             code = ITA2_SPACE;  
    else if (c == '\r')            code = ITA2_CR;  
    else if (c == '\n')            code = ITA2_LF;  
    else {  
      // поиск в FIGS  
      code = 0xFF;  
      for (uint8_t k = 0; k < 32; k++)  
        if (ita2_figs[k] == c) { code = k; need_figs = true; break; }  
      if (code == 0xFF) continue;         // символ вне ITA-2 — пропуск  
    }  
  
    // Переключение регистра  
    if (need_figs && !figs) {  
      uint8_t s = ITA2_FIGS;  
      tones[n] = RTTY_SPACE; s_dur[n] = 2; n++;  
      for (int b = 0; b < 5; b++) { tones[n] = (s >> b) & 1; s_dur[n] = 2; n++; }  
      tones[n] = RTTY_MARK; s_dur[n] = 3; n++;  
      figs = true;  
    } else if (!need_figs && figs) {  
      uint8_t s = ITA2_LTRS;  
      tones[n] = RTTY_SPACE; s_dur[n] = 2; n++;  
      for (int b = 0; b < 5; b++) { tones[n] = (s >> b) & 1; s_dur[n] = 2; n++; }  
      tones[n] = RTTY_MARK; s_dur[n] = 3; n++;  
      figs = false;  
    }  
  
    // start + 5 бит LSB-first + stop 1.5  
    tones[n] = RTTY_SPACE; s_dur[n] = 2; n++;  
    for (int b = 0; b < 5; b++) { tones[n] = (code >> b) & 1; s_dur[n] = 2; n++; }  
    tones[n] = RTTY_MARK; s_dur[n] = 3; n++;  
  }  
  
  // Хвост: mark для чистого завершения  
  for (int i = 0; i < 4 && n < buf_size; i++) { tones[n] = RTTY_MARK; s_dur[n] = 2; n++; }  
  return n;  
}  
  
// ----------------------------------------------------------------------------  
static void rtty_start(uint64_t t0_us) {  
  s_t_next   = t0_us;  
  s_pos      = 0;  
  s_finished = (s_total == 0);  
}  
  
// ----------------------------------------------------------------------------  
// Сервис: слоты переменной длины (стоп = 1.5 бита).  
// Просроченные слоты пропускаем — как в jtty_service.  
// ----------------------------------------------------------------------------  
static bool rtty_service(void) {  
  if (s_finished) return true;  
  
  uint64_t now = time_us_64();  
  
  // Пропуск просроченных слотов  
  while (s_pos < s_total) {  
    uint64_t dur = (uint64_t)s_dur[s_pos] * RTTY_HALF_US;  
    if (now < s_t_next + dur / 2) break;  
    s_t_next += dur;  
    s_pos++;  
  }  
  
  if (s_pos >= s_total) { s_finished = true; return true; }  
  if (now < s_t_next) return true;  
  
  uint64_t dur = (uint64_t)s_dur[s_pos] * RTTY_HALF_US;  
  if (vfo_active_backend() == VFO_BACKEND_SI5351) {  
    vfo_si5351_set_deadline(s_t_next + dur);  
  }  
  
  uint8_t t = s_tones[s_pos];  
  if (s_invert) t ^= 1;                   // mark<->space  
  
  if (!vfo_tone(t)) {  
    diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);  
    return false;  
  }  
  s_t_next += dur;  
  s_pos++;  
  
  if (s_pos >= s_total) s_finished = true;  
  return true;  
}  
  
static void rtty_abort(void) { s_finished = true; }  
static bool rtty_is_finished(void) { return s_finished; }  
  
// ----------------------------------------------------------------------------  
bool rtty_load_message(const char* msg, bool invert) {  
  s_invert = invert;  
  s_total  = rtty_encode(msg, s_tones, sizeof(s_tones));  
  return s_total > 0;  
}  
  
// ----------------------------------------------------------------------------  
static const Mode s_rtty = {  
  .desc        = rtty_desc,  
  .encode      = rtty_encode,  
  .start       = rtty_start,  
  .service     = rtty_service,  
  .abort       = rtty_abort,  
  .is_finished = rtty_is_finished,  
};  
  
const Mode* mode_rtty(void) { return &s_rtty; }
