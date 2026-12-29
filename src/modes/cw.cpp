// ============================================================================  
// src/modes/cw.cpp — мода CW (A1A, on-off keying), контракт Mode  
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
#include "../disp/disp.h"          // disp_putc/disp_text — эхо на дисплей
#include "../led.h"                // led_tx — TX-индикатор на [PIN_LED]
#include "../ui/gui_status.h"      // gui_status_set_char — телеметрия [ST]

// ----------------------------------------------------------------------------  
// Параметры мода  
// ----------------------------------------------------------------------------  
#define CW_NTONES     1  
#define CW_MAX_MSG    1024  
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
  
// Русская Морзе: индекс = буква - 'А' (0..31), Ё = Е.  
// UTF-8: А..п = D0 90..BF, р..я = D1 80..8F, Ё = D0 81, ё = D1 91.  
static const cw_sym_t CW_TAB_RU[32] = {  
    {0,2,0b01},    // А .-  
    {0,4,0b1000},  // Б -...  
    {0,3,0b011},   // В .--  
    {0,3,0b110},   // Г --.  
    {0,3,0b100},   // Д -..  
    {0,1,0b0},     // Е .  
    {0,4,0b0001},  // Ж ...-  
    {0,4,0b1100},  // З --..  
    {0,2,0b00},    // И ..  
    {0,4,0b0111},  // Й .---  
    {0,3,0b101},   // К -.-  
    {0,4,0b0100},  // Л .-..  
    {0,2,0b11},    // М --  
    {0,2,0b10},    // Н -.  
    {0,3,0b111},   // О ---  
    {0,4,0b0110},  // П .--.  
    {0,3,0b010},   // Р .-.  
    {0,3,0b000},   // С ...  
    {0,1,0b1},     // Т -  
    {0,3,0b001},   // У ..-  
    {0,4,0b0010},  // Ф ..-.  
    {0,4,0b0000},  // Х ....  
    {0,4,0b1010},  // Ц -.-.  
    {0,4,0b1110},  // Ч ---.  
    {0,4,0b1111},  // Ш ----  
    {0,4,0b1101},  // Щ --.-  
    {0,6,0b110110},// Ъ --.-- (разделительный)  
    {0,4,0b1011},  // Ы -.--  
    {0,4,0b1001},  // Ь -..-  
    {0,5,0b00100}, // Э ..-..  
    {0,4,0b0011},  // Ю ..--  
    {0,4,0b0101},  // Я .-.-  
};  
  
// Декодер UTF-8 кириллицы: возвращает индекс 0..31 или -1.  
// *consumed = 2 при успехе (двухбайтовый символ).  
static int8_t cw_utf8_ru(const char* p, uint8_t* consumed) {  
    uint8_t b0 = (uint8_t)p[0], b1 = (uint8_t)p[1];  
    *consumed = 1;  
    if (b0 == 0xD0) {    
        if (b1 >= 0x90 && b1 <= 0xAF) { *consumed = 2; return (int8_t)(b1 - 0x90); } // А..Я    
        if (b1 >= 0xB0 && b1 <= 0xBF) { *consumed = 2; return (int8_t)(b1 - 0xB0); } // а..п    
        if (b1 == 0x81)               { *consumed = 2; return 4; }
    }  
    if (b0 == 0xD1) {  
        if (b1 >= 0x80 && b1 <= 0x8F) { *consumed = 2; return (int8_t)(b1 - 0x80 + 16); } // р..я  
        if (b1 == 0x91)               { *consumed = 2; return 4; }                      // ё→Е  
    }  
    return -1;  
}  
  
static const cw_sym_t* cw_lookup(char c) {    
    if (c >= 'a' && c <= 'z') c -= 32;    
    for (uint8_t i = 0; i < CW_TAB_LEN; i++)    
        if (CW_TAB[i].ch == c) return &CW_TAB[i];    
    return nullptr;    
}    
  
// ----------------------------------------------------------------------------  
// Состояние сеанса (в общем буфере g_mode_scratch: 10240 + 10240 + 20480 = 40960 Б)
// ----------------------------------------------------------------------------  
#define s_key  ((uint8_t*)(g_mode_scratch + 0))
#define s_dur  ((uint8_t*)(g_mode_scratch + CW_MAX_ELEMS))
#define s_chr  ((uint16_t*)(g_mode_scratch + CW_MAX_ELEMS * 2))
static uint16_t s_total;    
static uint16_t s_pos;    
static uint64_t s_t_next;               // время начала текущего элемента    
static uint32_t s_dot_us;               // длительность точки, мкс    
static bool     s_finished;    
static char     s_msg[CW_MAX_MSG + 1];  // копия текста для эхо-вывода
static uint16_t s_cur_chr;              // индекс символа, кодируемого сейчас (encode)    
static int16_t  s_printed_chr;          // последний напечатанный символ (service) 
  
// ----------------------------------------------------------------------------  
static const ModeDesc s_desc = {  
  .id              = MODE_CW,  
  .ntones          = CW_NTONES,  
  .step_mHz        = 0,                  // один тон, сетки нет  
  .symbol_us       = 60000,              // номинал: точка при 20 WPM  
  .narrowband      = true,               // 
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
            if (d <= 255) {   
                s_dur[n-1] = (uint8_t)d;   
                s_chr[n-1] = s_cur_chr;   // слитая пауза принадлежит текущему символу  
                return true;   
            }      
        }
        if (n >= buf_size) return false;    
        tones[n] = key; s_key[n] = key; s_dur[n] = dur;    
        s_chr[n] = s_cur_chr;           // привязка элемента к символу    
        n++;    
        return true;    
    };    
    
    // Стартовая пауза 2 точки — даёт приёмнику захват до первого элемента    
    s_cur_chr = 0xFFFF;
    push(0, 2);    
    
    for (const char* p = msg; *p; p++) {      
        s_cur_chr = (uint16_t)(p - msg); // индекс байта в msg (0..1023)
        const cw_sym_t* s;  
        uint8_t u8len = 1;  
        if ((uint8_t)*p >= 0x80) {              // UTF-8: кириллица  
            int8_t ru = cw_utf8_ru(p, &u8len);  
            s = (ru >= 0) ? &CW_TAB_RU[ru] : nullptr;  
        } else {  
            s = cw_lookup(*p);  
        }  
        if (!s) { p += u8len - 1; continue; }   // неизвестный символ — пропуск  
        // после тела цикла: p += u8len - 1 — см. правку 3  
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
        p += u8len - 1;                         // UTF-8: пропустить 2-й байт
    }  
done:    
    // Хвост: тишина 3 точки для чистого завершения    
    s_cur_chr = 0xFFFF;
    push(0, 3);    
    return n;
}  
  
// ----------------------------------------------------------------------------  
static void cw_start(uint64_t t0_us) {    
    s_t_next      = t0_us;    
    s_pos         = 0;    
    s_finished    = (s_total == 0);    
    s_printed_chr = -1;    
    if (s_total > 0 && s_key[0] == 0) {
        vfo_key(false);   // сразу гасим стартовую несущую из st_tx_prepare() до первого знака
    }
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
  
    if (s_pos >= s_total) {    
        s_finished = true;
        led_tx(false);                   // TX-пин в тишину на выходе
        if (Serial) Serial.println('"'); // закрыть эхо-строку
        return true;    
    }    

    if (now < s_t_next) return true;    
    
    // Эхо: первый элемент нового символа → печатаем сам символ    
    if (s_chr[s_pos] != 0xFFFF && (int16_t)s_chr[s_pos] != s_printed_chr) {
        if (s_printed_chr < 0 && Serial) Serial.print(F("[CW] \""));  // открыть при 1-м символе  
        s_printed_chr = (int16_t)s_chr[s_pos];        
        char ec = s_msg[s_chr[s_pos]];  
        if (Serial) {  
            Serial.write(ec);  
            if ((uint8_t)ec >= 0xC0)            // UTF-8 lead byte → 2-й байт  
                Serial.write(s_msg[s_chr[s_pos] + 1]);  
        }  
        disp_putc(ec);                          // дисплей: lead byte    
        if ((uint8_t)ec >= 0xC0)    
            disp_putc(s_msg[s_chr[s_pos] + 1]); // + continuation  
        // телеметрия [ST]: ch как Unicode CP (UTF-8 → U+XXXX), idx = байтовый индекс  
        {  
            uint8_t b0 = (uint8_t)ec;  
            uint16_t cp = b0;  
            if (b0 >= 0xC0) {  
                uint8_t b1 = (uint8_t)s_msg[s_chr[s_pos] + 1];  
                cp = (uint16_t)(((b0 & 0x1F) << 6) | (b1 & 0x3F));  
            }  
            gui_status_set_char(cp, s_chr[s_pos], (uint16_t)strlen(s_msg));  
        }  
    }      
    
    if (!vfo_key(s_key[s_pos])) {
        diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);  
        return false;  
    }
    led_tx(s_key[s_pos] != 0);          // TX-пин мигает в такт ключу
    s_t_next += (uint64_t)s_dur[s_pos] * s_dot_us;
    s_pos++;    
    
    if (s_pos >= s_total) {    
        s_finished = true;
        led_tx(false);                   // TX-пин в тишину на выходе
        if (Serial) Serial.println('"');   // закрыть эхо-строку
    }    
    return true;
}  
  
static void cw_abort(void) {    
    s_finished = true;
    vfo_key(false);                          // ключ в тишину при аварии
    led_tx(false);                           // TX-пин тоже в тишину
    if (Serial) Serial.println(F("\" (abort)"));  // закрыть эхо-строку
}  

static bool cw_is_finished(void) { return s_finished; }  
  
// ----------------------------------------------------------------------------  
bool cw_load_message(const char* msg, uint8_t wpm) {
    if (wpm < 5) wpm = 5;
    if (wpm > 40) wpm = 40;
    strncpy(s_msg, msg, CW_MAX_MSG);         // для посимвольного эхо
    s_msg[CW_MAX_MSG] = 0;
    s_dot_us = 1200000UL / wpm;              // точка = 1200/wpm мс
    s_total  = cw_encode(msg, s_key, CW_MAX_ELEMS);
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

