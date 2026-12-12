// ============================================================================  
// vhf_cw.cpp — циклический CW-маяк поверх vfo_vhf  
//  
// Автомат: CHAR -> элементы символа -> паузы -> PERIOD -> повтор.  
// Ключ — vfo_vhf_key(): пин output (излучает) / Z (тишина).  
// Несущая поднята один раз в start (vfo_vhf_tune), дальше только key.  
// ============================================================================  
#include "vhf_cw.h"  
#include "vfo_vhf.h"  
#include "../watchdog.h"        // wd_report — на случай длинных посылок  
  
// Таблица Морзе: битовое поле MSB-first, 1=тире 0=точка (как cw_tx.cpp)  
struct cw_sym_t { char ch; uint8_t len; uint8_t bits; };  
static const cw_sym_t CW_TAB[] = {  
    {'A',2,0b01},{'B',4,0b1000},{'C',4,0b1010},{'D',3,0b100},{'E',1,0b0},  
    {'F',4,0b0010},{'G',3,0b110},{'H',4,0b0000},{'I',2,0b00},{'J',4,0b0111},  
    {'K',3,0b101},{'L',4,0b0100},{'M',2,0b11},{'N',2,0b10},{'O',3,0b111},  
    {'P',4,0b0110},{'Q',4,0b1101},{'R',3,0b010},{'S',3,0b000},{'T',1,0b1},  
    {'U',3,0b001},{'V',4,0b0001},{'W',3,0b011},{'X',4,0b1001},{'Y',4,0b1011},  
    {'Z',4,0b1100},  
    {'0',5,0b11111},{'1',5,0b01111},{'2',5,0b00111},{'3',5,0b00011},  
    {'4',5,0b00001},{'5',5,0b00000},{'6',5,0b10000},{'7',5,0b11000},  
    {'8',5,0b11100},{'9',5,0b11110},  
    {'.',6,0b010101},{',',6,0b110011},{'?',6,0b001100},{'/',5,0b10010},  
    {'=',5,0b10001},{'+',5,0b01010},{'-',6,0b100001},  
    {' ',0,0},  
};  
#define CW_TAB_LEN (sizeof(CW_TAB)/sizeof(CW_TAB[0]))  
  
#define CW_TEXT_MAX 64u  
  
static char     s_text[CW_TEXT_MAX];  
static uint8_t  s_tpos;          // текущий символ  
static uint8_t  s_bits, s_blen, s_bpos;  // элементы текущего символа  
static uint32_t s_dot_ms;        // длительность точки  
static uint32_t s_period_ms;     // пауза между посылками  
static uint32_t s_phase_end;     // millis() конца текущей фазы  
static bool     s_key;           // текущее состояние ключа  
static bool     s_active;  
static enum { PH_ELEM_ON, PH_GAP, PH_PERIOD } s_ph;  
  
static const cw_sym_t* cw_lookup(char c) {  
    if (c >= 'a' && c <= 'z') c -= 32;  
    for (uint8_t i = 0; i < CW_TAB_LEN; i++)  
        if (CW_TAB[i].ch == c) return &CW_TAB[i];  
    return nullptr;  
}  
  
static void cw_set_key(bool on) {  
    if (on != s_key) { s_key = on; vfo_vhf_key(on); }  
}  
  
// Переход к следующей фазе: элемент ON / пауза / следующий символ / период  
static void cw_advance(void) {  
    for (;;) {  
        if (s_bpos < s_blen) {  
            // следующий элемент символа  
            bool dash = (s_bits >> (s_blen - 1 - s_bpos)) & 1;  
            s_bpos++;  
            cw_set_key(true);  
            s_ph = PH_ELEM_ON;  
            s_phase_end = millis() + (dash ? 3u : 1u) * s_dot_ms;  
            return;  
        }  
        // символ кончился — следующий  
        char c = s_text[s_tpos];  
        if (c == 0) {                       // конец текста — пауза цикла  
            cw_set_key(false);  
            s_ph = PH_PERIOD;  
            s_phase_end = millis() + s_period_ms;  
            return;  
        }  
        s_tpos++;  
        const cw_sym_t* s = cw_lookup(c);  
        if (!s) continue;                   // неизвестный символ — пропуск  
        if (s->len == 0) {                  // пробел: межсловная пауза 7    
            cw_set_key(false);              // (3 уже дала прошлая буква → +4)    
            s_blen = 0xFF;                  // маркер: GAP уже финальная, не добивать +2    
            s_ph = PH_GAP;    
            s_phase_end = millis() + 4 * s_dot_ms;    
            return;    
        }    
        s_bits = s->bits; s_blen = s->len; s_bpos = 0;  
        // межэлементная пауза уже учтена в PH_GAP после элемента  
    }  
}  
  
bool vhf_cw_start(uint8_t pin, uint32_t freq_hz, const char* text,  
                  uint8_t wpm, uint16_t period_s) {  
    if (s_active || !text || !text[0]) return false;  
    if (wpm < 5) wpm = 5; if (wpm > 40) wpm = 40;  
    strncpy(s_text, text, CW_TEXT_MAX - 1);  
    s_text[CW_TEXT_MAX - 1] = 0;  
    s_dot_ms = 1200u / wpm;  
    s_period_ms = (uint32_t)period_s * 1000u;  
    if (!vfo_vhf_tune(pin, freq_hz)) return false;   // boost + PIO, ключ в Z  
    s_tpos = 0; s_bpos = 0; s_blen = 0; s_key = false;  
    s_active = true;  
    cw_advance();                                    // первый элемент  
    return true;  
}  
  
void vhf_cw_stop(void) {  
    if (!s_active) return;  
    s_active = false;  
    vfo_vhf_off();          // key off + clk_sys на номинал + deinit  
}  
  
void vhf_cw_poll(void) {  
    if (!s_active) return;  
    if ((int32_t)(millis() - s_phase_end) < 0) return;  
    wd_report(WD_CH_MAIN_LOOP);   // длинные посылки — отчёт по каналу  
    switch (s_ph) {  
    case PH_ELEM_ON:  
        cw_set_key(false);        // межэлементная пауза = 1 точка  
        s_ph = PH_GAP;  
        s_phase_end = millis() + s_dot_ms;  
        break;  
    case PH_GAP:    
        if (s_blen == 0xFF) {     // межбуквенная/межсловная пауза отыграна    
            s_blen = 0; s_bpos = 0;    
            cw_advance();    
            break;    
        }    
        if (s_bpos >= s_blen) {   // символ закончен — добить до межбуквенной 3    
            s_phase_end = millis() + 2 * s_dot_ms;    
            s_blen = 0xFF;        // маркер «межбуквенная отыграна»    
            return;               // остаёмся в PH_GAP    
        }    
        cw_advance();             // межэлементная 1 отыграна — следующий элемент    
        break;    
    case PH_PERIOD:    
        s_tpos = 0; s_bpos = 0; s_blen = 0;    
        cw_advance();             // новый цикл посылки    
        break;    
    }    
}    
  
bool vhf_cw_active(void) { return s_active; }
