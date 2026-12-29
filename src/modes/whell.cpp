// ============================================================================  
// src/modes/whell.cpp — мода WHELL (waterfall text), контракт Mode  
// Текст рисуется прямо на водопаде: каждая из 14 строк глифа 7x14 —  
// свой тон сетки (строка = частота, столбец = время).  
// «Чёрный» пиксель = тон строки на WHELL_PIXEL_MS, «белый» = тишина.  
// Шрифт — копия таблицы Feld Hell из hell.cpp (моды самостоятельны,  
// перекрёстных зависимостей нет; при правке шрифта править ОБЕ копии).  
// ============================================================================  
  
#include "mode_iface.h"  
#include "whell.h"  
#include "../vfo/vfo_iface.h"  
#include "../vfo/vfo.h"  
#include "../diagnostics.h"  
#include "../beacon_state.h"  
#include "../disp/disp.h"  
#include "../led.h"
#include "../ui/gui_status.h"      // gui_status_set_char — телеметрия [ST]
#include "../fonts/hell_font.h"
#include "../fonts/big_font.h"

// ----------------------------------------------------------------------------  
// Параметры мода  
// ----------------------------------------------------------------------------  
#define WHELL_ROWS        14     // строк глифа = тонов сетки  
#define WHELL_COLS         7     // столбцов в глифе
#define WHELL_STEP_HZ     50     // шаг между строками, Гц (полоса глифа ~1.6 кГц;    
                                 // подбирается под масштаб водопада)    
#define WHELL_PIXEL_MS    50     // длительность пикселя, мс (столбец = 0.7 с,    
                                 // глиф ~5.6 с; точки плотные, наклон минимальный)    
#define WHELL_MAX_MSG    128     // байт; кириллица = 2 байта/символ → ~64 рус. буквы
#define WHELL_PIX_GLYPH  (WHELL_ROWS * WHELL_COLS)   // 98 пикселей на глиф  
#define WHELL_GAP_PIX     3      // пустой столбец между глифами  
#define WHELL_LEAD_PIX   14      // стартовая пауза ~4 с    
#define WHELL_TAIL_PIX   14      // хвост ~4 с    
#define WHELL_MAX_PIXELS (WHELL_MAX_MSG * (WHELL_PIX_GLYPH + WHELL_GAP_PIX) \
                          + WHELL_LEAD_PIX + WHELL_TAIL_PIX)
// Ориентация и направление отрисовки (подбираются под водопад):    
// WHELL_FLIP_COL — зеркало по горизонтали (порядок столбцов в глифе);    
// WHELL_FLIP_ROW — зеркало по вертикали (низ букв в сторону большей частоты);    
// WHELL_DIR      — направление обхода столбцов (наклон штрихов, не зеркало).    
#define WHELL_FLIP_COL     0    
#define WHELL_FLIP_ROW     1    
#define WHELL_DIR          0     
#define WHELL_FLIP_TONE    1     // 1 = развернуть порядок тонов:    
                                 // row 0 → тон 0 (низ полосы) вместо тон 13  

// Декодер UTF-8: *pp → code point, продвигает указатель за символ.    
// Невалидные/неподдержанные последовательности → 0 (пропуск).    
static uint16_t whell_utf8_next(const char** pp) {    
    uint8_t c = (uint8_t)**pp;    
    (*pp)++;    
    if (c < 0x80) return c;                     // ASCII    
    if (c == 0xD0 || c == 0xD1) {               // кириллица U+0400..U+04FF    
        uint8_t c2 = (uint8_t)**pp;    
        if ((c2 & 0xC0) != 0x80) return 0;    
        (*pp)++;    
        return ((uint16_t)(c & 0x1F) << 6) | (c2 & 0x3F);    
    }    
    // прочие многобайтовые — пропустить continuation-байты    
    while (((uint8_t)**pp & 0xC0) == 0x80) (*pp)++;    
    return 0;    
}    

// ----------------------------------------------------------------------------  
// Буфер пикселей в общем буфере g_mode_scratch: 0 = тишина, 1..14 = тон строки
// ----------------------------------------------------------------------------  
#define s_pixels ((uint8_t*)g_mode_scratch)
#define WHELL_BUF_CAP ((uint16_t)sizeof(g_mode_scratch))

static uint16_t s_total;  
static uint64_t s_t0;  
static bool     s_key_state;  
static uint8_t  s_cur_tone;          // текущий выданный тон (0xFF = тишина)  
static bool     s_finished;  
static char     s_msg[WHELL_MAX_MSG + 1];  
static int16_t  s_printed_chr;
static uint16_t s_glyph_total;             // число печатных глифов — для [ST] sym=i/N

static uint8_t  s_font_id  = 0;            // 0 = 7x14 (hell_font), 1 = 16x24 (big_font)
static uint16_t s_step_hz  = WHELL_STEP_HZ;
static uint16_t s_pixel_ms = WHELL_PIXEL_MS;

void whell_set_submode(uint32_t submode) {
  if (submode == 0) {
    s_font_id  = 0;
    s_step_hz  = WHELL_STEP_HZ;
    s_pixel_ms = WHELL_PIXEL_MS;
    return;
  }
  uint8_t  fid  = (uint8_t)(submode / 100000UL);
  uint16_t step = (uint16_t)((submode / 100UL) % 1000UL);
  uint16_t pms  = (uint16_t)(submode % 100UL);
  s_font_id  = (fid == 1u) ? 1u : 0u;
  s_step_hz  = (step >= 5u && step <= 500u) ? step : WHELL_STEP_HZ;
  s_pixel_ms = (pms >= 5u && pms <= 250u)   ? pms  : WHELL_PIXEL_MS;
}

static int16_t whell_big_lookup(uint16_t cp) {
  if (cp >= '0' && cp <= '9') return (int16_t)(cp - '0');
  if (cp == '-') return 10;
  for (uint16_t i = 11; i < BIG_FONT_GLYPH_COUNT; i++) {
    if (kBigFontCodepoints[i] == cp) return (int16_t)i;
  }
  return -1;
}

static bool whell_has_glyph(uint16_t cp) {
  return (s_font_id == 1u) ? (whell_big_lookup(cp) >= 0) : (hell_font_lookup(cp) != nullptr);
}

// ----------------------------------------------------------------------------  
// ModeDesc  
// ----------------------------------------------------------------------------  
static ModeDesc s_whell_desc = {  
  MODE_WHELL,  
  WHELL_ROWS,                          // ntones = 14 или 24 — строка = тон  
  (uint64_t)WHELL_STEP_HZ * 1000ULL,   // step_mHz
  (uint32_t)WHELL_PIXEL_MS * 1000UL,   // symbol_us = пиксель  
  false,                               // narrowband  
  WHELL_MAX_MSG,  
  0                                    // base_offset_mHz  
};  
static const ModeDesc* whell_desc(void) {
  s_whell_desc.ntones    = (s_font_id == 1u) ? 24u : 14u;
  s_whell_desc.step_mHz  = (uint64_t)s_step_hz * 1000ULL;
  s_whell_desc.symbol_us = (uint32_t)s_pixel_ms * 1000UL;
  return &s_whell_desc;
}  
  
// ----------------------------------------------------------------------------    
// encode: сканирование ПО СТОЛБЦАМ (col = ось времени = горизонталь глифа).    
// Внутри столбца — row 0..13 сверху вниз; row 0 = верх глифа = тон 13 =    
// верх полосы. Чёрный пиксель → тон+1, белый → 0 (тишина).    
// ----------------------------------------------------------------------------    
static uint16_t whell_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {    
    uint32_t n = 0;    
    s_glyph_total = 0;
    uint8_t rows = (s_font_id == 1u) ? 24u : WHELL_ROWS;
    uint8_t cols = (s_font_id == 1u) ? 14u : WHELL_COLS;
    uint16_t pix_glyph = (uint16_t)rows * (uint16_t)cols;

    for (uint32_t i = 0; i < WHELL_LEAD_PIX && n < buf_size; i++) tones[n++] = 0;    
  
    for (const char* p = msg; *p; ) {    
        uint16_t cp = whell_utf8_next(&p);      // декод + продвижение p    
        if (!cp) continue;
        const hell_glyph_t* g7 = nullptr;
        int16_t bi = -1;
        if (s_font_id == 1u) {
            bi = whell_big_lookup(cp);
            if (bi < 0) continue;
        } else {
            g7 = hell_font_lookup(cp);
            if (!g7) continue;
        }
        if (n + pix_glyph + WHELL_GAP_PIX + WHELL_TAIL_PIX > buf_size) break;
  
        for (uint8_t ci = 0; ci < cols; ci++) {        
            uint8_t col = WHELL_DIR ? (cols - 1 - ci) : ci;    
            if (WHELL_FLIP_COL) col = cols - 1 - col;    
            for (uint8_t ri = 0; ri < rows; ri++) {        
                uint8_t row = WHELL_FLIP_ROW ? (rows - 1 - ri) : ri;
                bool black = false;
                if (s_font_id == 1u) {
                    black = ((kBigFont[bi][col][row >> 3] >> (row & 7u)) & 1u) != 0;
                } else {
                    black = ((g7->row[row] >> (15 - col)) & 1u) != 0;
                }
#if WHELL_FLIP_TONE    
                tones[n++] = black ? (uint8_t)(row + 1) : 0;            // row 0 → тон 0 (низ)    
#else    
                tones[n++] = black ? (uint8_t)(rows - row) : 0;         // row 0 → тон rows-1 (верх)    
#endif    
            }
        }  

        for (uint8_t i = 0; i < WHELL_GAP_PIX; i++) tones[n++] = 0;      
        s_glyph_total++;    
    }    
  
    for (uint32_t i = 0; i < WHELL_TAIL_PIX && n < buf_size; i++) tones[n++] = 0;  
    return (n > WHELL_LEAD_PIX) ? (uint16_t)n : 0;  
}  
  
// ----------------------------------------------------------------------------  
static void whell_start(uint64_t t0_us) {  
    s_t0          = t0_us;  
    s_key_state   = true;  
    s_cur_tone    = 0xFF;  
    s_finished    = false;  
    s_printed_chr = -1;  
}  
  
static bool whell_service(void) {  
    if (s_finished) return true;  
  
    uint64_t now = time_us_64();  
    if (now < s_t0) return true;  
  
    uint32_t pos = (uint32_t)((now - s_t0) / ((uint64_t)s_pixel_ms * 1000ULL));  
  
    if (pos >= s_total) {  
        s_finished = true;  
        vfo_key(false);  
        s_key_state = false;  
        led_tx(false);  
        if (Serial) Serial.println('"');  
        return true;  
    }  
  
    // Эхо: при входе в глиф печатаем его символ  
    if (pos >= WHELL_LEAD_PIX) {  
        uint32_t rows = (s_font_id == 1u) ? 24u : WHELL_ROWS;
        uint32_t cols = (s_font_id == 1u) ? 14u : WHELL_COLS;
        uint32_t pix_glyph = rows * cols;
        uint32_t rel   = pos - WHELL_LEAD_PIX;  
        uint32_t glyph = rel / (pix_glyph + WHELL_GAP_PIX);  
        uint32_t off   = rel % (pix_glyph + WHELL_GAP_PIX);  
        if (off < pix_glyph && (int16_t)glyph != s_printed_chr) {  
            uint32_t k = 0;    
            for (const char* q = s_msg; *q; ) {    
                const char* sym = q;                       // начало UTF-8 символа    
                uint16_t cp = whell_utf8_next(&q);    
                if (!cp || !whell_has_glyph(cp)) continue;    
                if (k == glyph) {      
                    if (s_printed_chr < 0 && Serial) Serial.print(F("[WHELL] \""));      
                    s_printed_chr = (int16_t)glyph;      
                    gui_status_set_char(cp, (uint16_t)glyph, s_glyph_total);  // [ST] sym=i/N
                    while (sym < q) {                      // печать всех байт символа      
                        if (Serial) Serial.write(*sym);      
                        disp_putc(*sym);      
                        sym++;      
                    }      
                    break;      
                }      
                k++;    
            }    
        }  
    }  
  
    uint8_t px = s_pixels[pos];  
    if (px == 0) {                              // белый пиксель — тишина  
        if (s_key_state) {  
            if (!vfo_key(false)) {  
                diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);  
                return false;  
            }  
            s_key_state = false;  
            s_cur_tone  = 0xFF;  
            led_tx(false);  
        }  
    } else {                                    // чёрный — тон строки px-1    
        uint8_t tone = (uint8_t)(px - 1);    
        // Порядок строго key→tone: vfo_tone() при опущенном ключе    
        // возвращает false (vfo.cpp: s_keyed==false → ошибка → TX_ABORT).    
        if (!s_key_state) {    
            if (!vfo_key(true)) {    
                diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);    
                return false;    
            }    
            s_key_state = true;    
            led_tx(true);    
            s_cur_tone  = 0xFF;                 // после подъёма ключа тон перевыдать    
        }    
        if (tone != s_cur_tone) {    
            if (!vfo_tone(tone)) {    
                diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);    
                return false;    
            }    
            s_cur_tone = tone;    
        }  
    }    
    return true;  
}  
  
static void whell_abort(void) {  
    s_finished = true;  
    vfo_key(false);  
    s_key_state = false;  
    led_tx(false);  
    if (Serial) Serial.println(F("\" (abort)"));  
}  

static bool whell_is_finished(void) { return s_finished; }  
  
// ----------------------------------------------------------------------------  
bool whell_load_message(const char* msg) {  
    if (!msg || !*msg) return false;  
    if (strlen(msg) > WHELL_MAX_MSG) return false;  
    strncpy(s_msg, msg, WHELL_MAX_MSG);  
    s_msg[WHELL_MAX_MSG] = 0;  
    s_total = whell_encode(msg, s_pixels, WHELL_BUF_CAP);  
    return s_total > 0;  
}  
  
// ----------------------------------------------------------------------------  
static const Mode s_whell = {  
  .desc        = whell_desc,  
  .encode      = whell_encode,  
  .start       = whell_start,  
  .service     = whell_service,  
  .abort       = whell_abort,  
  .is_finished = whell_is_finished,  
};  
  
const Mode* mode_whell(void) { return &s_whell; }

