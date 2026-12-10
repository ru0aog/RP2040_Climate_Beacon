#pragma once  
// ============================================================================  
// log_ring.h — кольцевой бинарный лог LOG.TXT во Flash RP2040 (512 КБ)  
// Спецификация V2.3:  
//  - запись 32 байта: seq + epoch + 5 параметров + резерв + CRC32;  
//  - кольцо 16384 позиции (~114 суток при замере/10 мин);  
//  - erase-ahead: сектор N+1 всегда стёрт заранее, стирание — сразу при  
//    пересечении границы сектора, не лениво перед записью;  
//  - восстановление: скан кольца, CRC32, max(seq) → write pointer;  
//  - во время TX запись откладывается в RAM-очередь (8 записей);  
//  - LOG.TXT синтезируется в CSV при чтении — на диске бинарных данных нет.  
// ============================================================================  
  
#include <Arduino.h>  
  
// ----------------------------------------------------------------------------  
// Запись кольца — 32 байта, 8 записей на страницу 256 Б, 128 на сектор 4 КБ  
// ----------------------------------------------------------------------------  
struct LogRec {  
  uint32_t seq;           // монотонный номер записи (физический порядок)  
  uint32_t epoch;         // unix time замера (календарное время, может быть 0)  
  int16_t  t_cpu_x10;     // температура CPU (ADC4), °C×10; INT16_MIN = NA  
  int16_t  t_rtc_x10;     // температура DS3231, °C×10; INT16_MIN = NA  
  int16_t  t_clim_x10;    // климатический датчик, °C×10; INT16_MIN = NA  
  uint16_t press_x10;     // давление, гПа×10; UINT16_MAX = NA  
  uint16_t humid_x10;     // влажность, %×10; UINT16_MAX = NA  
  uint16_t reserved;      // резерв (0)  
  uint8_t  padding[8];    // резерв расширения формата (0xFF)  
  uint32_t crc32;         // CRC32 первых 28 байт  
};  
static_assert(sizeof(LogRec) == 32, "LogRec must be 32 bytes");  
  
// ----------------------------------------------------------------------------  
// API  
// ----------------------------------------------------------------------------  
  
// Инициализация: скан кольца (CRC + max(seq)), восстановление write pointer  
// и состояния erase-ahead. Вызывать из setup() после flash_store_init().  
void log_ring_init();  
  
// Поставить замер в лог. Значения уже в формате LogRec (°C×10, гПа×10, %×10);    
// INT16_MIN / UINT16_MAX = NA. Если Flash недоступен (TX, Core 1 не    
// припаркован) — запись уходит в RAM-очередь и доезжает через    
// log_ring_flush_deferred(). Возвращает false только если очередь переполнена.    
bool log_ring_append(int16_t t_cpu_x10, int16_t t_rtc_x10, int16_t t_clim_x10,    
                     uint16_t press_x10, uint16_t humid_x10);    

// Вариант с явным epoch — для LOGTEST (синтетика с разнесённым временем).  
// epoch=0 → подставляется rtc_epoch(), поведение как у log_ring_append.  
bool log_ring_append_at(uint32_t epoch,  
                        int16_t t_cpu_x10, int16_t t_rtc_x10, int16_t t_clim_x10,  
                        uint16_t press_x10, uint16_t humid_x10);

// Сбросить отложенные записи во Flash. Вызывать из st_idle() каждый цикл.  
void log_ring_flush_deferred();  
  
// Число валидных записей в кольце (после скана).  
uint32_t log_ring_count();  
  
// Размер синтезируемого LOG.TXT в байтах (кэш, обновляется при append/scan).  
uint32_t log_ring_synth_len();  
  
// Синтез LOG.TXT: скопировать в buf до len байт CSV, начиная с offset.  
// Возвращает число скопированных байт. Чистая функция чтения — без Flash-оп.  
uint32_t log_ring_synth(uint32_t offset, uint8_t* buf, uint32_t len);

uint32_t log_ring_seq_next(void);   // следующий seq (для диагностики/LOGTEST)

// Отчёт за период [t0,t1] (epoch UTC): статистика + эпизоды ниже порога.    
// thr_x10 — порог в °C×10 (0 = 0.0°C). emit вызывается построчно (CRLF в строках).    
// Потоково по кольцу, RAM ~200 Б независимо от объёма.    
void log_ring_report(uint32_t t0, uint32_t t1, int16_t thr_x10,    
                     void (*emit)(const char*));

// Парсинг даты/времени в epoch (для REPORT и др.)  
uint32_t lr_dt_to_epoch_pub(int y, int mo, int d, int h, int mi, int s);  

void log_ring_epoch_to_dt(uint32_t epoch, char* date, char* tim);  // date[12], tim[10]  
