#pragma once  
// ============================================================================  
// src/storage/log_ring.h — кольцевой бинарный лог LOG.TXT во Flash RP2040 (512 КБ)  
// Спецификация V2.3:  
//  - запись 32 байта: magic + fmt_ver + seq + epoch + event/arg/aux + CRC32;    
//  - журнал событий маяка (diag_event): TX_START/FINISH/ABORT, STATE_CHANGE,    
//    BOOT, RTC_ERROR, FLASH_ERROR и т.д.;    
//  - кольцо 16384 позиции;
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
#define LR_MAGIC    0x4C52   // 'LR' — маркер формата записи    
#define LR_FMT_VER  0x02     // версия формата: 2 = журнал событий    
  
struct LogRec {    
  uint16_t magic;         // LR_MAGIC — отсев записей чужого/старого формата    
  uint8_t  fmt_ver;       // LR_FMT_VER — версия формата    
  uint8_t  event;         // код события (EV_* из diagnostics.h)    
  uint32_t seq;           // монотонный номер записи (физический порядок)    
  uint32_t epoch;         // unix time события (0 = RTC невалиден)    
  uint8_t  arg;           // аргумент события (как в diag_event)    
  uint8_t  reserved0;     // резерв (0xFF)    
  uint16_t reserved1;     // резерв (0xFFFF)    
  uint32_t aux;           // доп. данные: freq_hz для TX_START, uptime_s и т.п.    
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
  
// Поставить событие в лог. Вызывается из diag_event() — журнал зеркалит    
// диагностический поток. aux — доп. данные (0 если нет). Если Flash    
// недоступен (TX, Core 1 не припаркован) — запись уходит в RAM-очередь    
// и доезжает через log_ring_flush_deferred(). false = очередь переполнена.    
bool log_ring_append_ev(uint8_t event, uint8_t arg, uint32_t aux);    
  
// Вариант с явным epoch — для LOGTEST (синтетика с разнесённым временем).    
// epoch=0 → подставляется rtc_epoch().    
bool log_ring_append_ev_at(uint32_t epoch, uint8_t event, uint8_t arg, uint32_t aux);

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
uint32_t log_ring_dropped(void);    // события, потерянные при полной TX-очереди 

// Парсинг даты/времени в epoch (для REPORT и др.)  
uint32_t lr_dt_to_epoch_pub(int y, int mo, int d, int h, int mi, int s);  

void log_ring_epoch_to_dt(uint32_t epoch, char* date, char* tim);  // date[12], tim[10]  
