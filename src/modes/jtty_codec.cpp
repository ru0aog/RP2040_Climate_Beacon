/**    
 * ============================================================================    
 *  src/modes/jtty_codec.cpp — Реализация библиотеки кодирования JTTY (WSJT-X 3.3)  
 *  ver.1.05 от 2026-10-16, код портирован RU0AOG  
 * ============================================================================    
 *  См. jtty_codec.h — обзор протокола, API и атрибуция.    
 *    
 *  Структура файла:    
 *    1. Алфавит    
 *    2. Атом TEXT5 -> 32-битное тело (jtty_pack_atom)    
 *    3. Пакер сообщения (нормализация + нарезка по 5 символов)    
 *    4. FEC: CRC-12 + tail-biting свёртка + Gray-маппинг -> 59 тонов  
 *    
 *  Портировано из WSJT-X 3.3 (GPLv3, авторы: Joe Taylor K1JT,    
 *  Steve Franke K9AN и др.):    
 *    - jtty_source_codec.f90 — TEXT5-атом источника, ALPHABET    
 *    - tbcc.f90            — CRC-12(0x80F) + tail-biting свёртка K=10, r=1/2,    
 *                          полиномы 0o1167/0o1545, Gray-маппинг дибитов    
 * ============================================================================    
 */    

#include "jtty_codec.h"
#include "mode_iface.h"
#include <string.h>
#include <ctype.h> 
  
/* ============================================================================    
 * 1. Алфавит    
 * ============================================================================ */    
  
/* Sync-преамбула: 13 фиксированных индексов тонов в начале каждого кадра. */    
const uint8_t JTTY_IS13[JTTY_NSYNC] = {0,2,2,3,0,0,3,2,1,3,1,2,0};    
  
/* Алфавит источника (jtty_source_codec.f90), 64 символа.      
 * Индекс символа = 6 бит; TEXT5 упаковывает 5 символов = 30 бит.      
 * Пробел — индекс 36; '=' входит в алфавит (позиция после '_').      
 * Апостроф зарезервирован как маркер русского регистра ('XXXX). */      
const char JTTY_ALPHABET[65] =    
    "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ +-./?!\"#$%,&*()_'=[]{}<>|:;";    
  
static int source_index(char c) {    
    const char* p = strchr(JTTY_ALPHABET, c);    
    return p ? (int)(p - JTTY_ALPHABET) : -1;    
}    

/* --- Русский регистр (порт gen_jtty_12K_wav_ru.py) ----------------------  
 * Маркер: апостроф в первой позиции TEXT5-атома, далее 4 символа  
 * транслита. Кириллица приходит в UTF-8 (2 байта: D0 xx / D1 xx).  
 * Необратимые пары: Е/Ё→E, И/Й→I, Ш/Щ→X, Ъ/Ь→", Ч→4, Э→&. */  
#define JTTY_RUS_MARK '\''  
  
/* Транслит кодпоинта U+0410..U+044F (+Ёё) -> символ TEXT5, 0 если не RU */  
static char ru_translit(uint16_t cp) {  
    static const char T[] = {  
        /*А*/'A',/*Б*/'B',/*В*/'W',/*Г*/'G',/*Д*/'D',/*Е*/'E',/*Ж*/'V',  
        /*З*/'Z',/*И*/'I',/*Й*/'I',/*К*/'K',/*Л*/'L',/*М*/'M',/*Н*/'N',  
        /*О*/'O',/*П*/'P',/*Р*/'R',/*С*/'S',/*Т*/'T',/*У*/'U',/*Ф*/'F',  
        /*Х*/'H',/*Ц*/'C',/*Ч*/'4',/*Ш*/'X',/*Щ*/'X',/*Ъ*/'"',/*Ы*/'Y',  
        /*Ь*/'"',/*Э*/'&',/*Ю*/'J',/*Я*/'Q'  
    };  
    if (cp == 0x0401 || cp == 0x0451) return 'E';          /* Ё ё */  
    if (cp >= 0x0410 && cp <= 0x042F) return T[cp - 0x0410];  
    if (cp >= 0x0430 && cp <= 0x044F) return T[cp - 0x0430];  
    return 0;  
}  
  
/* Читает один символ UTF-8: возвращает кодпоинт, *adv = длина в байтах.  
 * Невалидные последовательности -> cp = байт, adv = 1. */  
static uint16_t utf8_next(const char* p, int* adv) {  
    uint8_t b = (uint8_t)p[0];  
    if (b < 0x80) { *adv = 1; return b; }  
    if ((b & 0xE0) == 0xC0 && (p[1] & 0xC0) == 0x80) {  
        *adv = 2;  
        return (uint16_t)(((b & 0x1F) << 6) | (p[1] & 0x3F));  
    }  
    *adv = 1; return b;  
}  

/* ============================================================================    
 * 2. Атом TEXT5 -> 32-битное тело (jtty_source_codec.f90)    
 *    i2=3: n32 = top30(30 бит)<<2 | 3    
 * ============================================================================ */    
  
bool jtty_pack_atom(const JttyAtom* atom, bool eom, uint64_t* payload34)    
{    
    uint32_t n32 = 0;    
    switch (atom->kind) {    
    case JTTY_ATOM_TEXT5: {                /* i2=3: top30(30)+3 */    
        uint32_t top30 = 0;    
        for (int i = 0; i < 5; i++) {    
            char c = atom->text[i] ? atom->text[i] : ' ';    
            int ix = source_index(c);    
            if (ix < 0) return false;    
            top30 = 64u * top30 + (uint32_t)ix;    
        }    
        n32 = 4u * top30 + 3u;    
        break;    
    }    
    default:    
        return false;                      /* CALL/EXCH/CONTROL/GRID4 удалены */    
    }    
    /* frame(1:32)=n32 MSB-first, frame(33)='0' резерв, frame(34)=EOM */    
    *payload34 = ((uint64_t)n32 << 2) | (eom ? 1ULL : 0ULL);    
    return true;    
}    
  
bool jtty_pack_atoms(const JttyAtom* atoms, int natoms,    
                     uint64_t* frames, int* nframes, int is_final)    
{    
    bool final_ok = (is_final < 0) || (is_final != 0);
    *nframes = 0;
    if (natoms < 1 || natoms > JTTY_MAX_FRAMES) return false;
    for (int i = 0; i < natoms; i++) {
        bool eom = (i == natoms - 1) && final_ok;
        if (!jtty_pack_atom(&atoms[i], eom, &frames[i])) return false;
    }
    *nframes = natoms;
    return true;
}

/* ============================================================================    
 * 3. Пакер сообщения — только свободный текст    
 *    Нормализация (uppercase, '~'->' ', мусор->'#', схлопывание пробелов),    
 *    затем нарезка TEXT5-атомами по 5 символов. Позывные НЕ распознаются —    
 *    строка "CQ RU0AOG CQ TESTING BEACON" уходит как чистый текст;    
 *    приёмник WSJT-X декодирует TEXT5-атомы штатно.    
 * ============================================================================ */    
static void normalize_jtty(char* s) {      
    /* верхний регистр; '~'->' '; недопустимые символы -> '#';      
     * схлопывание пробелов и trim. Кириллица (UTF-8, 2 байта)      
     * пропускается целиком — для русского сегмента. */      
    char* r = s; char* w = s; bool sp = true;      
    while (*r) {      
        int adv;      
        uint16_t cp = utf8_next(r, &adv);      
        if (adv == 2 && ru_translit(cp)) {          /* кириллица — как есть */      
            *w++ = *r++; *w++ = *r++;      
            sp = false;      
            continue;      
        }      
        char c = (char)toupper((unsigned char)*r);      
        if (c == '~') c = ' ';      
        if (c == ' ') {      
            if (!sp) *w++ = ' ';      
            sp = true;      
        } else {      
            if (source_index(c) < 0) c = '#';      
            *w++ = c;      
            sp = false;      
        }      
        r++;      
    }      
    if (w > s && w[-1] == ' ') w--;      
    *w = 0;      
}      
  
bool jtty_pack_message(const char* umsg_in, JttyFrameList* fl,    
                       int exchange_profile, int is_final)    
{    
    (void)exchange_profile;    
    char* const msg     = (char*)(g_mode_scratch + 4620);
    JttyAtom* const atoms = (JttyAtom*)(g_mode_scratch + 4944);
    char* const seg     = (char*)(g_mode_scratch + 5392);
    strncpy(msg, umsg_in, JTTY_MAX_MSG); msg[JTTY_MAX_MSG] = 0;
    normalize_jtty(msg);    
    if (!msg[0]) return false; 

    /* Сегментация по алфавиту (split_text_segments из референса):  
     *  - кириллица образует RU-сегменты -> атомы 'XXXX (маркер+4 транслита);  
     *  - латиница/цифры -> обычные 5-символьные атомы;  
     *  - пробел внутри RU-сегмента остаётся; пробел завершает латинский  
     *    сегмент и прилипает к началу следующего;  
     *  - пунктуация TEXT5 (не пробел, не апостроф) — нейтральная:  
     *    внутри RU-сегмента остаётся, сама сегмент не начинает. */  
    int na = 0;      
    int len = (int)strlen(msg);      
    int pos = 0;      
    bool pending_space = false;      
  
    while (pos < len && na < JTTY_MAX_FRAMES) {      
        int adv;      
        bool is_ru = (utf8_next(msg + pos, &adv) , adv == 2) &&      
                     ru_translit(utf8_next(msg + pos, &adv)) != 0;      
        /* собрать сегмент */      
        int sl = 0; 
        if (pending_space) { seg[sl++] = ' '; pending_space = false; }      
        while (pos < len) {      
            uint16_t cp = utf8_next(msg + pos, &adv);      
            bool ru_c = (adv == 2) && ru_translit(cp);      
            char c = msg[pos];      
            bool neutral = (adv == 1) && source_index(c) >= 0 &&      
                           !isalnum((unsigned char)c) &&      
                           c != ' ' && c != JTTY_RUS_MARK;      
            if (is_ru) {      
                if (ru_c || neutral || c == ' ') {      
                    if (ru_c) { seg[sl++] = ru_translit(cp); }      
                    else      { seg[sl++] = c; }      
                    pos += adv;      
                } else break;                       /* латиница — конец сегмента */      
            } else {      
                if (ru_c) break;                    /* кириллица — конец сегмента */      
                if (c == ' ') { pending_space = true; pos++; break; }      
                seg[sl++] = c; pos++;      
            }      
        }      
        /* хвостовые пробелы RU-сегмента -> в начало следующего */      
        if (is_ru) {      
            while (sl > 0 && seg[sl-1] == ' ') { sl--; pending_space = true; }      
        }      
        seg[sl] = 0;      
        if (sl == 0) continue;      
  
        if (is_ru) {      
            /* атомы 'XXXX: маркер + до 4 символов транслита */      
            for (int i = 0; i < sl && na < JTTY_MAX_FRAMES; i += 4) {      
                JttyAtom* a = &atoms[na];      
                memset(a, 0, sizeof(*a));      
                a->kind = JTTY_ATOM_TEXT5;      
                a->text[0] = JTTY_RUS_MARK;      
                int k = 1;      
                for (int j = i; j < i + 4 && j < sl; j++) a->text[k++] = seg[j];      
                while (k < 5) a->text[k++] = ' ';      
                a->text[5] = 0;      
                na++;      
            }      
        } else {      
            for (int i = 0; i < sl && na < JTTY_MAX_FRAMES; i += 5) {      
                JttyAtom* a = &atoms[na];      
                memset(a, 0, sizeof(*a));      
                a->kind = JTTY_ATOM_TEXT5;      
                int k = 0;      
                for (int j = i; j < i + 5 && j < sl; j++) a->text[k++] = seg[j];      
                while (k < 5) a->text[k++] = ' ';      
                a->text[5] = 0;      
                na++;      
            }      
        }      
    }      
    if (na == 0) return false;        
    if (pos < len) return false;      /* текст не влез в лимит кадров */        
    
    /* EOM на границах слов, не реже EOM_PERIOD кадров (message_frames    
     * из референса): граница слова — атом кончается пробелом, или    
     * следующий начинается с пробела, или это последний атом.    
     * Если в окне границы нет — EOM на конце окна (гарантия периода). */    
    #define JTTY_EOM_PERIOD 8    
    bool final_ok = (is_final < 0) || (is_final != 0);    
    bool eom[JTTY_MAX_FRAMES] = {false};    
    int last_eom = -1, i = 0;    
    while (i < na) {    
        int wend = last_eom + JTTY_EOM_PERIOD;    
        if (wend > na - 1) wend = na - 1;    
        int cut = -1;    
        for (int j = i; j <= wend; j++) {    
            bool boundary = (j == na - 1)    
                || (atoms[j].text[4] == ' ')        /* кончается пробелом */    
                || (atoms[j + 1].text[0] == ' ');   /* следующий с пробела */    
            if (boundary) cut = j;    
        }    
        if (cut < 0) cut = wend;                    /* слово длиннее окна */    
        eom[cut] = true;    
        last_eom = cut;    
        i = cut + 1;    
    }    
    if (!final_ok) eom[na - 1] = false;             /* не финал — хвост без EOM */    
    
    fl->nframes = 0;    
    for (int k = 0; k < na; k++) {    
        if (!jtty_pack_atom(&atoms[k], eom[k], &fl->frames[k])) return false;    
    }    
    fl->nframes = na;    
    return true;    
}    
  
/* ============================================================================    
 * 4. FEC: CRC-12(0x80F) + tail-biting свёртка K=10 (0o1167/0o1545)    
 *    + Gray-маппинг дибитов -> 59 индексов тонов (is13 + 46 данных)    
 * ============================================================================ */    
#define JTTY_NU        9          /* constraint length - 1 (K=10)          */    
#define JTTY_G0        01167      /* образующие полиномы (octal, tbcc.f90) */    
#define JTTY_G1        01545    
#define JTTY_CRC_POLY  0x80F      /* CRC-12 полином                        */    
  
static inline int parity32(uint32_t x) {    
    x ^= x >> 16; x ^= x >> 8; x ^= x >> 4; x ^= x >> 2; x ^= x >> 1;    
    return (int)(x & 1);    
}    
  
/* CRC-12 поверх 34 бит payload (MSB-first), как tbcc_append_crc из tbcc.f90 */    
uint16_t jtty_crc12(const uint8_t* info_bits /*34*/) {  
    uint16_t reg = 0;    
    for (int i = 0; i < JTTY_PAYLOAD_BITS; i++) {    
        uint16_t fb = (uint16_t)(((reg >> 11) ^ info_bits[i]) & 1);    
        reg = (uint16_t)(((reg << 1) & 0xFFF) ^ (fb ? JTTY_CRC_POLY : 0));    
    }    
    return reg;    
}    
  
void jtty_payload_to_tones(uint64_t payload34, uint8_t* itone /*59*/)    
{    
    /* info[0..33] = payload MSB-first; info[34..45] = CRC MSB-first */    
    uint8_t info[JTTY_INFO_BITS];    
    for (int i = 0; i < JTTY_PAYLOAD_BITS; i++)    
        info[i] = (uint8_t)((payload34 >> (33 - i)) & 1);    
    uint16_t crc = jtty_crc12(info);    
    for (int i = 0; i < 12; i++)    
        info[JTTY_PAYLOAD_BITS + i] = (uint8_t)((crc >> (11 - i)) & 1);    
  
    /* Tail-biting: стартовое состояние 9-битного регистра = последние    
     * NU бит информационного слова (tbcc.f90, tbcc_encode). */    
    uint16_t reg10 = 0;    
    for (int t = 0; t < JTTY_NU; t++)    
        reg10 = (uint16_t)((reg10 << 1) | info[JTTY_INFO_BITS - JTTY_NU + t]);    
  
    for (int i = 0; i < JTTY_NSYNC; i++) itone[i] = JTTY_IS13[i];    
  
    /* 46 дибитов данных; Gray-маппинг из tbcc_encode:    
     * (b0,b1): 00->0, 01->1, 11->2, 10->3  == GRAY4[2*b0+b1] */    
    static const uint8_t GRAY4[4] = {0, 1, 3, 2};    
    for (int i = 0; i < JTTY_INFO_BITS; i++) {    
        reg10 = (uint16_t)(((reg10 << 1) | info[i]) & 0x3FF);    
        uint8_t b0 = (uint8_t)parity32(reg10 & JTTY_G0);    
        uint8_t b1 = (uint8_t)parity32(reg10 & JTTY_G1);    
        itone[JTTY_NSYNC + i] = GRAY4[(b0 << 1) | b1];    
    }    
}    
  
int jtty_encode_message(const char* msg, uint8_t* tones)    
{    
    JttyFrameList fl;    
    if (!jtty_pack_message(msg, &fl, 0, -1))    
        return 0;    
    for (int f = 0; f < fl.nframes; f++)    
        jtty_payload_to_tones(fl.frames[f], tones + (size_t)f * JTTY_NSYMS);    
    return fl.nframes;    
}
