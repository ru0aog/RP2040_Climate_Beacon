#pragma once
// ============================================================================
// src/storage/report_store.h — кольцевое хранилище текстовых отчётов (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Спецификация:
//  - Хранение текстовых сводок во Flash из расчёта один отчёт на один сектор
//    стирания с 32-байтным заголовком, именем 8.3 без терминатора, временем
//    генерации, номером поколения и контрольной суммой CRC32;
//  - Кольцевая перезапись старейших отчётов при заполнении окна с поддержанием
//    заранее стёртого следующего сектора и восстановлением порядка при загрузке;
//  - Безопасное стирание и постраничное программирование из SRAM с парковкой
//    второго ядра.
//
// Зависимости:
//   - Файлы: src/storage/flash_store.h, src/trx/core_sync.h,
//            src/diagnostics.h, src/rtc.h, src/watchdog.h
//            (<hardware/flash.h>, <hardware/sync.h>)
//   - Аппаратура/шины: внешняя QSPI Flash микроконтроллера RP2040
//
// Порядок использования (API):
//   1. report_store_init() — сканирование секторов и восстановление индекса
//      отчётов при старте в setup();
//   2. report_store_append() — сохранение нового сформированного отчёта во Flash;
//   3. report_store_count() / report_store_get() — получение количества и
//      указателей на текст отчётов в хронологическом порядке для USB-диска;
//   4. report_store_wipe() — полная очистка области отчётов по команде.
// ============================================================================

#include <Arduino.h>    
#include "flash_store.h"   // FS_SECTOR_SIZE, FS_RPT_FLASH_LEN    

// Заголовок сектора отчёта (32 Б), далее — текст отчёта  
#define RPT_MAGIC     0x52505421u   // "RPT!"  
#define RPT_HDR_SIZE  32u  
#define RPT_TEXT_MAX  (FS_SECTOR_SIZE - RPT_HDR_SIZE)   // 4064 Б  
#define RPT_SECTORS   (FS_RPT_FLASH_LEN / FS_SECTOR_SIZE) // 64  
  
void     report_store_init();                 // скан кольца при boot  
// name83 — ровно 12 байт "MM-DD_AA.TXT", БЕЗ NUL-терминатора  
bool     report_store_append(const char name83[12],    
                             const uint8_t* text, uint32_t len); // +erase-ahead    
// k-й от старейшего: name83 — 12 байт без NUL; false — нет записи    
bool     report_store_get(uint8_t k, char name83[12], uint32_t* epoch,    
                          const uint8_t** text, uint32_t* len);    
uint8_t  report_store_count();                // число валидных отчётов  
void     report_store_wipe();                 // стереть всё окно    
bool     report_store_dirty();                // флаг «каталог устарел»    
void     report_store_clear_dirty();  