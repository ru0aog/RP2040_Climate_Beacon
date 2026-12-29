#pragma once
// ============================================================================
// src/modes/jtty_codec.h — кодек источника и канала 4-FSK протокола JTTY (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Спецификация:
//  - Упаковка текста (64-символьный алфавит: латиница, цифры, знаки и полная
//    кириллица) в 34-битные атомы TEXT5 (5 символов в 32-битном теле + 2 бита
//    маршрута/типа кадра);
//  - Помехоустойчивое кодирование канала: контрольная сумма CRC-12 (0x80F),
//    tail-biting свёрточный кодер (K=10, rate 1/2, полиномы 0o1167/0o1545),
//    Gray-маппинг дибитов и синхровектор -> 59 канальных тонов 4-FSK;
//  - Портировано из WSJT-X 3.3 (GPLv3, авторы: Joe Taylor K1JT,
//    Steve Franke K9AN и др.: jtty_source_codec.f90, tbcc.f90).
//
// Зависимости:
//   - Файлы: нет (только стандартный <Arduino.h>)
//   - Аппаратура/шины: нет
//
// Порядок использования (API):
//   1. jtty_pack_message() — нормализация строки и нарезка на последовательность
//      34-битных кадров TEXT5;
//   2. jtty_payload_to_tones() — канальное кодирование кадра в 59 тонов (0..3).
// ============================================================================

#include <Arduino.h>  
  
#define JTTY_NSYMS        59        // тонов в кадре
#define JTTY_NTONES       4  
#define JTTY_STEP_MHZ     31250ULL  // шаг сетки, мГц (31.25 Гц, как референс)    
#define JTTY_SYMBOL_US    32000UL   // длительность символа, мкс (32 мс)
#define JTTY_NSYNC        13        // sync-тонов  
#define JTTY_INFO_BITS    46        // payload + CRC  
#define JTTY_PAYLOAD_BITS 34  
#define JTTY_MAX_MSG      320       // макс. длина сообщения, байт UTF-8  
#define JTTY_MAX_FRAMES   64        // макс. кадров (до 256 кириллицы / 320 латиницы; 64*59 = 3776 Б)
  
// Виды атомов сообщения  
enum JttyAtomKind : uint8_t {  
  JTTY_ATOM_TEXT5 = 0,   // 5 символов текста  
  JTTY_ATOM_EOM          // конец сообщения  
};  
  
// Атом — элемент сообщения до упаковки в кадр  
struct JttyAtom {  
  uint8_t kind;               // JttyAtomKind  
  char    text[6];            // до 5 символов + NUL  
};  
  
// Список кадров — результат упаковки сообщения  
struct JttyFrameList {  
  uint64_t frames[JTTY_MAX_FRAMES];   // payload34 каждого кадра  
  int      nframes;  
};  
  
// Упаковка одного атома в payload34  
bool jtty_pack_atom(const JttyAtom* atom, bool eom, uint64_t* payload34);  
  
// Упаковка массива атомов в кадры  
bool jtty_pack_atoms(const JttyAtom* atoms, int natoms,  
                     uint64_t* frames, int* nframes, int is_final);  
  
// Упаковка текстового сообщения в кадры  
bool jtty_pack_message(const char* msg, JttyFrameList* fl,  
                       int frame_start, int is_final);  
  
// CRC-12 по 34 битам payload  
uint16_t jtty_crc12(const uint8_t* info);  
  
// Кадр payload34 → 59 индексов тонов (13 sync + 46 data)  
void jtty_payload_to_tones(uint64_t payload34, uint8_t* itone);  
  
// Сообщение → плоский массив тонов всех кадров; возвращает число тонов  
int jtty_encode_message(const char* msg, uint8_t* tones);

