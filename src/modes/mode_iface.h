#pragma once
// ============================================================================
// src/modes/mode_iface.h — абстрактный контракт кодеков видов связи (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Спецификация:
//  - Единый полиморфный интерфейс для всех 20 поддерживаемых видов связи
//    (описание сетки частот, кодирование сообщения, старт, неблокирующее
//    обслуживание таймингов символов, аварийный сброс и флаг завершения);
//  - Общий разделяемый буфер в RAM (40 КБ) для рабочих массивов активного кодека;
//  - Полная изоляция логики модуляции от аппаратного синтезатора частоты:
//    кодеки управляют несущей и тонами только через менеджер VFO.
//
// Зависимости:
//   - Файлы: src/trx/tx_seq.h (<Arduino.h>)
//   - Аппаратура/шины: нет
//
// Порядок использования (API):
//   1. mode_by_id() — получение указателя на реализацию кодека по идентификатору;
//   2. encode() — предварительная подготовка символов/кадров сообщения;
//   3. start() / service() / is_finished() — пошаговое ведение передачи в
//      главном цикле без блокировок;
//   4. abort() — немедленное прерывание передачи при сбое или команде стоп.
// ============================================================================

#include <Arduino.h>  
  
// ----------------------------------------------------------------------------  
// Идентификаторы модов (mode в TaskItem / TX.TXT)  
// ----------------------------------------------------------------------------  
enum ModeId : uint8_t {  
  MODE_JTTY = 0,  
  MODE_RTTY,  
  MODE_RSID,  
  MODE_CW,          // CW: 1 тон, on-off keying через vfo_key()
  MODE_SEQ,         // секвенсор сегментов {RSID}{CAR}{PAUSE}{REP}
  MODE_HELL,        // Feld Hell: растровый OOK, 7x14, 122.5 бод
  MODE_WHELL,       // waterfall text: 14 тонов, глиф по частоте
  MODE_AX25,
  MODE_OLIVIA,      // Olivia 8/250
  MODE_CONTESTIA,   // Contestia 8/250
  MODE_MFSK16,      // MFSK16
  MODE_THOR,        // THOR
  MODE_NAVTEX,      // NAVTEX / SITOR-B (modes/navtex.cpp)
  MODE_DOMINOEX,    // DominoEX 8
  MODE_FSQ,         // FSQ-4.5
  MODE_IFKP,        // IFKP
  MODE_WSPR,        // WSPR-2 (modes/wspr.cpp)
  MODE_QRSS,        // QRSS / DFCW / FSKCW (modes/qrss.cpp)
  MODE_FT8,         // FT8 / FT4 / JS8 (modes/ft8.cpp)
  MODE_PSK31,       // BPSK31 / BPSK63 (modes/psk31.cpp)
  MODE_SSTV,        // SSTV Robot 36/72, Martin M1/M2, Scottie S1/S2 (modes/sstv.cpp)
  MODE_COUNT
};
  
// ----------------------------------------------------------------------------  
// Описание мода — статические параметры для VFO и планировщика  
// ----------------------------------------------------------------------------  
struct ModeDesc {  
  ModeId   id;  
  uint8_t  ntones;            // число тонов (JTTY = 4)  
  uint64_t step_mHz;          // шаг сетки (JTTY = 31.25 Гц = 31250 мГц)  
  uint32_t symbol_us;         // длительность символа (JTTY = 32000)  
  bool     narrowband;        // требовать узкополосный режим DDS  
  uint16_t max_msg_len;       // макс. длина сообщения до 1024 — длинные UTF-8 сообщения 
  int64_t  base_offset_mHz;   // смещение тона 0 от freq_hz задачи  
};  
  
// ----------------------------------------------------------------------------  
// Контракт мода  
// ----------------------------------------------------------------------------  
struct Mode {  
  const ModeDesc* (*desc)(void);  
  
  // Кодирование сообщения в последовательность тонов.  
  // buf_size — защита от переполнения; возвращает число символов  
  // или 0 при ошибке (сообщение не влезло/недопустимо).  
  uint16_t (*encode)(const char* msg, uint8_t* tones, uint16_t buf_size);  
  
  // Подготовка к сеансу: сброс позиции, запоминание t0.  
  void (*start)(uint64_t t0_us);  
  
  // Сервисный вызов из loop(): если наступил слот очередного  
  // символа — выдать его через vfo_tone(). Возвращает false при  
  // ошибке VFO → вызывающий делает TX_ABORT.  
  bool (*service)(void);  
  
  // Аварийная остановка (кадр не догоняется).  
  void (*abort)(void);  
  
  // Все символы переданы.  
  bool (*is_finished)(void);  
};  
  
// Фабрики модов    
const Mode* mode_jtty(void);    
const Mode* mode_rtty(void);    
const Mode* mode_rsid(void);
const Mode* mode_cw(void);
const Mode* mode_seq(void);      // секвенсор сегментов (trx/tx_seq.cpp)
const Mode* mode_hell(void);     // Feld Hell (modes/hell.cpp)
const Mode* mode_whell(void);    // waterfall text (modes/whell.cpp)
const Mode* mode_ax25(void);     // AX.25 UI-кадр, AFSK Bell 202 (modes/ax25.cpp)
const Mode* mode_olivia(void);   // Olivia 8/250 (modes/olivia.cpp)
const Mode* mode_contestia(void);// Contestia 8/250 (modes/contestia.cpp)
const Mode* mode_mfsk16(void);   // MFSK16 (modes/mfsk16.cpp)
const Mode* mode_thor(void);     // THOR (modes/thor.cpp)
const Mode* mode_dominoex(void); // DominoEX 8 (modes/dominoex.cpp)
const Mode* mode_fsq(void);      // FSQ-4.5 (modes/fsq.cpp)
const Mode* mode_ifkp(void);     // IFKP (modes/ifkp.cpp)
const Mode* mode_navtex(void);   // NAVTEX (modes/navtex.cpp)
const Mode* mode_wspr(void);     // WSPR-2 (modes/wspr.cpp)
const Mode* mode_qrss(void);     // QRSS / DFCW / FSKCW (modes/qrss.cpp)
const Mode* mode_ft8(void);      // FT8 / FT4 / JS8 (modes/ft8.cpp)
const Mode* mode_psk31(void);    // BPSK31 / BPSK63 (modes/psk31.cpp)
const Mode* mode_sstv(void);     // SSTV (modes/sstv.cpp)
  
// Доступ к мода по id (для scheduler: task->mode)  
const Mode* mode_by_id(uint8_t id);  

// Общий рабочий scratch-буфер для всех мод (одновременно активна только одна мода)
#define MODE_SCRATCH_BYTES (40u * 1024u)
extern uint8_t g_mode_scratch[MODE_SCRATCH_BYTES];
 
