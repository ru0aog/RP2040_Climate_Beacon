// ============================================================================  
// cw.cpp — мода CW (A1A, on-off keying), контракт Mode  
// Порт old/vhf_cw.cpp под неблокирующий контракт: вся посылка кодируется  
// заранее в последовательность (ключ, длительность в точках), service()  
// выдаёт элементы по расписанию t_n через vfo_key().  
// Тайминги (PARIS): точка=1, тире=3, межэлементная=1, межбуквенная=3,  
// межсловная=7 (в единицах точки).  
// ============================================================================  
  
#include "mode_iface.h"  
#include "cw.h"  
#include "../vfo/vfo_iface.h"  
#include "../vfo/vfo.h"  
#include "../diagnostics.h"  
#include "../beacon_state.h"  
  
// ----------------------------------------------------------------------------  
// Параметры мода  
// ----------------------------------------------------------------------------  
#define CW_NTONES     1  
#define CW_MAX_MSG    80  
#define CW_MAX_ELEMS  (CW_MAX_MSG * 10)   // ~5 элементов + паузы на символ  
#define CW_DEF_WPM    20  
  
// ----------------------------------------------------------------------------  
// Таблица Морзе: битовое поле MSB-first, 1=тире 0=точка (как old/vhf_cw.cpp)  
// ----------------------------------------------------------------------------  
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
  
static const cw_sym_t* cw_lookup(char c) {  
    if (c >= 'a' && c <= 'z') c -= 32;  
    for (uint8_t i = 0; i < CW_TAB_LEN; i++)  
        if (CW_TAB[i].ch == c) return &CW_TAB[i];  
    return nullptr;  
}  
  
// ----------------------------------------------------------------------------  
// Состояние сеанса  
// ----------------------------------------------------------------------------  
static uint8_t  s_key[CW_MAX_ELEMS];    // 1 = излучаем, 0 = тишина  
static uint8_t  s_dur[CW_MAX_ELEMS];    // длительность в точках (1..7)  
static uint16_t s_total;  
static uint16_t s_pos;  
static uint64_t s_t_next;               // время начала текущего элемента  
static uint32_t s_dot_us;               // длительность точки, мкс  
static bool     s_finished;  
  
// ----------------------------------------------------------------------------  
static const ModeDesc s_desc = {  
  .id              = MODE_CW,  
  .ntones          = CW_NTONES,  
  .step_mHz        = 0,                  // один тон, сетки нет  
  .symbol_us       = 60000,              // номинал: точка при 20 WPM  
  .narrowband      = false,  
  .max_msg_len     = CW_MAX_MSG,  
  .base_offset_mHz = 0,                  // несущая ровно на freq_hz задачи  
};  
  
static const ModeDesc* cw_desc(void) { return &s_desc; }  
  
// ----------------------------------------------------------------------------  
// Кодирование: текст -> последовательность (ключ, длительность в точках).  
// tones[] по контракту получает состояние ключа (0/1) — service() подаёт  
// его в vfo_key(). Длительности — в параллельном s_dur[].  
// ----------------------------------------------------------------------------  
static uint16_t cw_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {  
    uint16_t n = 0;  
  
    // Слияние с предыдущей паузой (паузы складываются: 1+2=3 межбукв., +4=7 межслов.)  
    auto push = [&](uint8_t key, uint8_t dur) -> bool {  
        if (n > 0 && s_key[n-1] == key && key == 0) {  
            uint16_t d = s_dur[n-1] + dur;  
            if (d <= 255) { s_dur[n-1] = (uint8_t)d; return true; }  
        }  
        if (n >= buf_size) return false;  
        tones[n] = key; s_key[n] = key; s_dur[n] = dur; n++;  
        return true;  
    };  
  
    // Стартовая пауза 2 точки — даёт приёмнику захват до первого элемента  
    push(0, 2);  
  
    for (const char* p = msg; *p; p++) {  
        const cw_sym_t* s = cw_lookup(*p);  
        if (!s) continue;                       // неизвестный символ — пропуск  
        if (s->len == 0) {                      // пробел: добить до межсловной 7  
            if (!push(0, 4)) break;             // (1 межэл. + 2 межбукв. уже есть)  
            continue;  
        }  
        for (uint8_t i = 0; i < s->len; i++) {  
            bool dash = (s->bits >> (s->len - 1 - i)) & 1;  
            if (!push(1, dash ? 3 : 1)) goto done;  
            if (!push(0, 1)) goto done;         // межэлементная пауза  
        }  
        if (!push(0, 2)) break;                 // добивка до межбуквенной 3  
    }  
done:  
    // Хвост: тишина 3 точки для чистого завершения  
    push(0, 3);  
    return n;  
}  
  
// ----------------------------------------------------------------------------  
static void cw_start(uint64_t t0_us) {  
    s_t_next   = t0_us;  
    s_pos      = 0;  
    s_finished = (s_total == 0);  
}  
  
// ----------------------------------------------------------------------------  
// Сервис: слоты переменной длины (в единицах точки).  
// Просроченные слоты пропускаем — как в rtty_service.  
// ----------------------------------------------------------------------------  
static bool cw_service(void) {  
    if (s_finished) return true;  
  
    uint64_t now = time_us_64();  
  
    // Пропуск просроченных слотов  
    while (s_pos < s_total) {  
        uint64_t dur = (uint64_t)s_dur[s_pos] * s_dot_us;  
        if (now < s_t_next + dur / 2) break;  
        s_t_next += dur;  
        s_pos++;  
    }  
  
    if (s_pos >= s_total) { s_finished = true; return true; }  
    if (now < s_t_next) return true;  
  
    if (!vfo_key(s_key[s_pos])) {  
        diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);  
        return false;  
    }  
    s_t_next += (uint64_t)s_dur[s_pos] * s_dot_us;  
    s_pos++;  
  
    if (s_pos >= s_total) s_finished = true;  
    return true;  
}  
  
static void cw_abort(void) {  
    s_finished = true;  
    vfo_key(false);                          // ключ в тишину при аварии  
}  
static bool cw_is_finished(void) { return s_finished; }  
  
// ----------------------------------------------------------------------------  
bool cw_load_message(const char* msg, uint8_t wpm) {  
    if (wpm < 5) wpm = 5;  
    if (wpm > 40) wpm = 40;  
    s_dot_us = 1200000UL / wpm;              // точка = 1200/wpm мс  
    s_total  = cw_encode(msg, s_key, sizeof(s_key));  
    return s_total > 0;  
}  
  
// ----------------------------------------------------------------------------  
static const Mode s_cw = {  
  .desc        = cw_desc,  
  .encode      = cw_encode,  
  .start       = cw_start,  
  .service     = cw_service,  
  .abort       = cw_abort,  
  .is_finished = cw_is_finished,  
};  
  
const Mode* mode_cw(void) { return &s_cw; }
