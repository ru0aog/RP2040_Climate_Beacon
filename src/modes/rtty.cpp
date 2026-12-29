// ============================================================================  
// src/modes/rtty.cpp — мода RTTY (дефолт 45.45 бод / 170 Гц), ITA-2/МТК-2    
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
#include "../disp/disp.h"          // disp_putc — эхо на OLED 
#include "../led.h"                // led_tx — TX-индикатор на [PIN_LED]
#include "../ui/gui_status.h"      // gui_status_set_char — телеметрия [ST]

extern void vfo_si5351_set_deadline(uint64_t t_boundary_us);  
  
// ----------------------------------------------------------------------------  
// Параметры мода  
// ----------------------------------------------------------------------------  
#define RTTY_NTONES      2  
#define RTTY_DEF_BAUD_X100  4545u    // дефолт 45.45 бод  
#define RTTY_DEF_SHIFT_HZ   170      // дефолт разнос, Гц  
  
// Текущие параметры (rtty_set_params); дефолты = классика 45.45/170  
static uint32_t s_half_us   = 11000; // полубит, мкс  
static uint32_t s_shift_mHz = 170000;// разнос, мГц (по модулю)

#define RTTY_MAX_MSG     128        // сообщение маяка — десятки символов  
// 15 полубит на код; на символ до 3 кодов (FIGS+LTRS+символ) + DIDLE + LTRS    
#define RTTY_MAX_SYMS  (RTTY_MAX_MSG * 3 * 15 + 30)   // 5790 слотов
  
// Тоны: 0 = space, 1 = mark (до инверсии)
#define RTTY_SPACE  0
#define RTTY_MARK   1

// ----------------------------------------------------------------------------
// ITA-2: коды LTRS (индекс = 'A'..'Z')
// ----------------------------------------------------------------------------
static const uint8_t ita2_ltrs[26] = {    
   3, 25, 14,  9,  1, 13, 26, 20,  6, 11, 15, 18, 28,    
  12, 24, 22, 23, 10,  5, 16,  7, 30, 19, 29, 21, 17    
};    
// FIGS для тех же кодов (0 = нет FIGS-эквивалента → шлём LTRS)  
static const char ita2_figs[32] = {  
// 0    1    2    3    4    5    6    7  
   0,  '3',  0 , '-',  0 , '\'', '8', '7',    
   0,  '$', '4',  0 , ',', '!', ':', '(',    
  '5', '+', ')', '2', '#', '6', '0', '1',  
   '9', '?', '&',  0 , '.', '/', '=',  0  
}; 
#define ITA2_LTRS  0x1F  
#define ITA2_FIGS  0x1B  
#define ITA2_SPACE 0x04  
#define ITA2_CR    0x08  
#define ITA2_LF    0x02  

// ----------------------------------------------------------------------------    
// МТК-2: кириллица UTF-8 → коды (регистр RUS, сдвиг = 0x00)    
// Индекс = код МТК-2, значение = Unicode (младший байт первым, как в референсе)    
// ----------------------------------------------------------------------------    
static const uint16_t mtk2_rus[32] = {  
  0,      0x95D0, 0,      0x90D0, 0,      0xA1D0, 0x98D0, 0xA3D0,  // Е А С И У  
  0,      0x94D0, 0xA0D0, 0x99D0, 0x9DD0, 0xA4D0, 0xA6D0, 0x9AD0,  // Д Р Й Н Ф Ц К  
  0xA2D0, 0x97D0, 0x9BD0, 0x92D0, 0xA5D0, 0xABD0, 0x9FD0, 0xAFD0,  // Т З Л В Х Ы П Я  
  0x9ED0, 0x91D0, 0x93D0, 0,      0x9CD0, 0xACD0, 0xA8D0, 0        // О Б Г М Ь Ш  
};  
#define MTK2_RUS  0x00   // код сдвига в русский регистр (blank)    

// ----------------------------------------------------------------------------  
// Состояние сеанса (в общем буфере g_mode_scratch)
// ----------------------------------------------------------------------------  
#define s_tones ((uint8_t*)(g_mode_scratch + 0))
#define s_dur   ((uint8_t*)(g_mode_scratch + 5792))
static uint16_t s_total;  
static uint16_t s_pos;  
static uint64_t s_t_next;                 // время начала текущего символа  
static bool     s_finished = true;  
static bool     s_invert;  
  
// Эхо: символ посылки = 15 полубитовых слотов (start2 + 5×2 + stop3).  
// s_sym_echo[i] = печатный символ для i-го кода; 0 = служебный  
// (DIDLE-преамбула, сдвиги регистра, хвост mark — без эха).  
#define RTTY_SYM_SLOTS  7    // записей на код: start + 5 бит + stop  
static char     s_sym_echo[RTTY_MAX_MSG]; // по символу на код, хватает с запасом    
static uint16_t s_sym_idx;                // номер текущего кода в посылке    
static uint16_t s_sym_total;              // фактическое число кодов — для [ST] total    
static uint8_t  s_slot_in_sym;            // слот внутри кода 0..6

// ----------------------------------------------------------------------------  
static ModeDesc s_desc = {    
  .id              = MODE_RTTY,    
  .ntones          = RTTY_NTONES,    
  .step_mHz        = 170000,    
  .symbol_us       = 22000,    
  .narrowband      = true,    
  .max_msg_len     = RTTY_MAX_MSG,    
  .base_offset_mHz = -85000,  // тон0 = -shift/2 от центра    
};    
  
// Применение параметров задачи. Вызывать ДО vfo_prepare_grid —    
// desc->step_mHz/base_offset_mHz должны быть актуальны при построении сетки.  
void rtty_set_params(uint16_t baud_x100, int16_t shift_hz) {  
  if (baud_x100 == 0) baud_x100 = RTTY_DEF_BAUD_X100;  
  if (shift_hz  == 0) shift_hz  = RTTY_DEF_SHIFT_HZ;  
  baud_x100 = (uint16_t)constrain(baud_x100, 1000, 30000);   // 10..300 бод  
  int16_t sh = (int16_t)constrain(shift_hz < 0 ? -(int32_t)shift_hz : shift_hz,  
                                  50, 2000);                 // |shift| 50..2000  
  s_invert    = (shift_hz < 0);  
  s_half_us   = 50000000UL / baud_x100;   // полубит = 0.5/бод, мкс  
  s_shift_mHz = (uint32_t)sh * 1000;  
  s_desc.step_mHz        = s_shift_mHz;  
  s_desc.symbol_us       = 2 * s_half_us;  
  s_desc.base_offset_mHz = -(int64_t)(s_shift_mHz / 2);  
}  
  
bool rtty_is_inverted(void) { return s_invert; }

bool rtty_display_window_ok(void) {
  // На скоростях <= 75 бод (s_half_us >= 6600 мкс) стоп-бит длится >= 19.8 мс.
  // В этот момент тон MARK уже стоит, а I2C-страница OLED (~3.5 мс) укладывается с 5-кратным запасом.
  return (!s_finished && s_half_us >= 6600UL && s_slot_in_sym == 6);
}
  
static const ModeDesc* rtty_desc(void) { return &s_desc; }  
  
// ----------------------------------------------------------------------------  
// Кодирование: ASCII → ITA-2 → (тон, длительность)  
// ----------------------------------------------------------------------------  
static uint16_t rtty_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {  
  // s_dur заполняется параллельно; buf_size применим и к нему  
  uint16_t n = 0;
  uint16_t sym = 0;                       // номер кода (для эхо-таблицы) 
  uint8_t reg = 0;                        // 0=LTRS, 1=FIGS, 2=RUS    
  
  // DIDLE: 7 записей mark = 15 полубит (6×2 + 1×3) — ровно один код по длине,  
  // сохраняет выравнивание эхо-счётчика по RTTY_SYM_SLOTS.  
  for (int i = 0; i < 7 && n < buf_size; i++) { tones[n] = RTTY_MARK; s_dur[n] = (i == 6) ? 3 : 2; n++; }      
  if (sym < RTTY_MAX_MSG) s_sym_echo[sym] = 0;           // преамбула — без эха    
  sym++;
  
  // Явный LTRS-регистр первым кодом: декодер мог остаться в FIGS/RUS  
  // после шума — без этого первые буквы уйдут в цифры/знаки.  
  {  
    uint8_t s = ITA2_LTRS;  
    tones[n] = RTTY_SPACE; s_dur[n] = 2; n++;              // start  
    for (int b = 0; b < 5; b++) { tones[n] = (s >> b) & 1; s_dur[n] = 2; n++; }  
    tones[n] = RTTY_MARK; s_dur[n] = 3; n++;               // stop 1.5  
    if (sym < RTTY_MAX_MSG) s_sym_echo[sym] = 0;           // служебный — без эха  
    sym++;
  }  
  
  for (const char* p = msg; *p && n + 15 < buf_size; p++) {  
    uint8_t c = (uint8_t)*p;      
    uint8_t code; uint8_t need_reg = 0;   // 0=LTRS, 1=FIGS, 2=RUS      
    uint16_t u = 0;                       // пара МТК-2 (для эхо кириллицы)  
    
    // Кириллица UTF-8: пары 0xD0/0xD1 + второй байт
    if (c == 0xD0 || c == 0xD1) {
      uint8_t c2 = (uint8_t)p[1];
      if (!c2) break;
      p++;                                // съели второй байт
      u = ((uint16_t)c2 << 8) | c;  
      // строчные -> заглавные: а..п (D0 B0..BF) -> А..П (D0 90..9F),
      // р..я (D1 80..8F) -> Р..Я (D0 A0..AF); Ё/ё -> Е
      if (c == 0xD0 && c2 >= 0xB0 && c2 <= 0xBF) u = ((uint16_t)(c2 - 0x20) << 8) | 0xD0;
      else if (c == 0xD1 && c2 >= 0x80 && c2 <= 0x8F) u = ((uint16_t)(c2 + 0x20) << 8) | 0xD0;
      if (u == 0x81D0 || u == 0x91D1) u = 0x95D0;   // Ё/ё -> Е
      code = 0xFF;
      for (uint8_t k = 0; k < 32; k++)
        if (mtk2_rus[k] == u) { code = k; need_reg = 2; break; }
      if (code == 0xFF) continue;         // буква вне МТК-2 — пропуск
    } else {    
      if (c >= 'a' && c <= 'z') c -= 32;    
      if (c >= 'A' && c <= 'Z')      code = ita2_ltrs[c - 'A'];    
      else if (c == ' ')             code = ITA2_SPACE;    
      else if (c == '\r')            code = ITA2_CR;    
      else if (c == '\n')            code = ITA2_LF;    
      else {    
        code = 0xFF;    
        for (uint8_t k = 0; k < 32; k++)    
          if (ita2_figs[k] == (char)c) { code = k; need_reg = 1; break; }    
        if (code == 0xFF) continue;       // символ вне ITA-2 — пропуск    
      }    
    }    
    
    // Переключение регистра (LTRS/FIGS/RUS)    
    if (need_reg != reg) {    
      uint8_t s = (need_reg == 1) ? ITA2_FIGS : (need_reg == 2) ? MTK2_RUS : ITA2_LTRS;    
      tones[n] = RTTY_SPACE; s_dur[n] = 2; n++;    
      for (int b = 0; b < 5; b++) { tones[n] = (s >> b) & 1; s_dur[n] = 2; n++; }    
      tones[n] = RTTY_MARK; s_dur[n] = 3; n++;    
      reg = need_reg;
      if (sym < RTTY_MAX_MSG) s_sym_echo[sym] = 0;         // сдвиг — без эха  
      sym++;
    }    
  
    // start + 5 бит LSB-first + stop 1.5  
    tones[n] = RTTY_SPACE; s_dur[n] = 2; n++;  
    for (int b = 0; b < 5; b++) { tones[n] = (code >> b) & 1; s_dur[n] = 2; n++; }  
    tones[n] = RTTY_MARK; s_dur[n] = 3; n++;
    if (sym < RTTY_MAX_MSG) {    
      if (need_reg == 2)    
        s_sym_echo[sym] = (char)(u >> 8);     // второй байт UTF-8 (уже заглавная)    
      else    
        s_sym_echo[sym] = (char)c;            // ASCII (c уже приведён к верхнему)    
    }    
    sym++;
  }  
  
  // Хвост: mark для чистого завершения    
  for (int i = 0; i < 4 && n < buf_size; i++) { tones[n] = RTTY_MARK; s_dur[n] = 2; n++; }    
  s_sym_total = sym;   // фактическое число кодов — для [ST] total    
  return n;    
}  
  
// ----------------------------------------------------------------------------  
static void rtty_start(uint64_t t0_us) {  
  s_t_next   = t0_us;  
  s_pos      = 0;
  s_sym_idx  = 0;
  s_slot_in_sym = 0;
  s_finished = (s_total == 0);
  if (Serial) Serial.print('"');          // открыть эхо-строку, как в CW  
}  
  
// ----------------------------------------------------------------------------  
// Сервис: слоты переменной длины (стоп = 1.5 бита).    
// Просроченный слот — пропуск не более одного за вызов (см. ниже).    
// ----------------------------------------------------------------------------  
static bool rtty_service(void) {  
  if (s_finished) return true;  
  
  uint64_t now = time_us_64();  
  
  // Просроченный слот — пропускаем не более ОДНОГО за вызов.  
  // Массовый skip (while) при блокировке выше по стеку съедал посылку  
  // целиком: TX_FINISH через ~2 с вместо полного текста.  
  if (s_pos < s_total) {    
    uint64_t dur = (uint64_t)s_dur[s_pos] * s_half_us;   
    if (now >= s_t_next + dur / 2) {    
      s_t_next += dur;    
      s_pos++;  
      if (++s_slot_in_sym >= RTTY_SYM_SLOTS) { s_slot_in_sym = 0; s_sym_idx++; }  
    }  
  }    
  
  if (s_pos >= s_total) { s_finished = true; led_tx(false); return true; }
  if (now < s_t_next) return true;    
    
  uint64_t dur = (uint64_t)s_dur[s_pos] * s_half_us;   
  if (vfo_active_backend() == VFO_BACKEND_SI5351) {  
    vfo_si5351_set_deadline(s_t_next + dur);  
  }  

  // Граница кода: печатный символ — в эхо (Serial + OLED)    
  if (s_slot_in_sym == 0 && s_sym_idx < RTTY_MAX_MSG) {    
    char ec = s_sym_echo[s_sym_idx];      
    if (ec) {      
      if (Serial) Serial.print(ec);      
      if ((uint8_t)ec >= 0x80) disp_putc((char)0xD0); // ведущий байт UTF-8 для кириллицы на OLED
      disp_putc(ec);
      // Телеметрия [ST]: ec для кириллицы = второй байт пары 0xD0    
      // (нормализован до заглавной в encode) — восстанавливаем CP.    
      uint8_t b = (uint8_t)ec;      
      // кириллица: хранится второй байт пары 0xD0 (0x90..0xBF = А..п)    
      uint16_t cp = (b >= 0x80) ? (uint16_t)(0x0400 + b - 0x80) : b;    
      gui_status_set_char(cp, s_sym_idx, s_sym_total);        
    }    
  }   

  uint8_t t = s_tones[s_pos];  
  if (s_invert) t ^= 1;                   // mark<->space  
  led_tx(t == RTTY_MARK);                 // TX-пин = уровень MARK

  if (!vfo_tone(t)) {  
    diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);  
    return false;  
  }  
  s_t_next += dur;  
  s_pos++;  
  if (++s_slot_in_sym >= RTTY_SYM_SLOTS) { s_slot_in_sym = 0; s_sym_idx++; }

  if (s_pos >= s_total) {  
    s_finished = true; led_tx(false);  
    if (Serial) Serial.println('"');      // закрыть эхо-строку  
  }  
  return true;
}  
  
static void rtty_abort(void) {  
  s_finished = true; led_tx(false);  
  if (Serial) Serial.println('"');        // закрыть эхо-строку при обрыве  
}

static bool rtty_is_finished(void) { return s_finished; }  
  
// ----------------------------------------------------------------------------  
bool rtty_load_message(const char* msg, bool invert) {      
  (void)invert;   // инверсия задаётся rtty_set_params (знак shift)
  s_total  = rtty_encode(msg, s_tones, RTTY_MAX_SYMS);  
  if (Serial) Serial.printf("[RTTY] msg='%s' len=%u total=%u\n",  
                          msg, (unsigned)strlen(msg), (unsigned)s_total);  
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

