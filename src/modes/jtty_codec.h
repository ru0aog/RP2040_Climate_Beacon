#pragma once  
// ============================================================================  
// src/modes/jtty_codec.h — кодек JTTY (TEXT5), актуальная версия  
// Кадр: 13 sync-тонов + 46 информационных (34 payload + 12 CRC) = 59 тонов.  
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

