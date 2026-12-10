#pragma once  
// ============================================================================  
// report_store.h — кольцевое хранилище текстовых отчётов RPT_*.TXT во Flash  
//  
// Окно FS_RPT_FLASH_OFF (0x100000..0x13FFFF, 256 КБ, 64 сектора по 4 КБ):  
//   - один отчёт = один сектор: заголовок 32 Б + текст до RPT_TEXT_MAX;  
//   - имя 8.3 ровно 12 байт БЕЗ NUL ("MM-DD_AA.TXT" авто / "MM-DD_NN.TXT" ручной);  
//   - erase-ahead: сектор (write+1)%64 всегда стёрт; переполнение — кольцо;  
//   - восстановление: скан секторов, валидация magic+len+CRC32 текста.  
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