#pragma once  
#include <Arduino.h>  
#include "flash_store.h"   // FS_SECTOR_SIZE, FS_RPT_FLASH_LEN  

// Заголовок сектора отчёта (32 Б), далее — текст отчёта  
#define RPT_MAGIC     0x52505421u   // "RPT!"  
#define RPT_HDR_SIZE  32u  
#define RPT_TEXT_MAX  (FS_SECTOR_SIZE - RPT_HDR_SIZE)   // 4064 Б  
#define RPT_SECTORS   (FS_RPT_FLASH_LEN / FS_SECTOR_SIZE) // 64  
  
void     report_store_init();                 // скан кольца при boot  
bool     report_store_append(const char name83[12],  
                             const uint8_t* text, uint32_t len); // +erase-ahead  
uint8_t  report_store_count();                // число валидных отчётов  
// k-й от старейшего: имя/epoch/указатель на текст/длина. false — нет  
bool     report_store_get(uint8_t k, char name83[12], uint32_t* epoch,  
                          const uint8_t** text, uint32_t* len);  
void     report_store_wipe();                 // стереть всё окно  
bool     report_store_dirty();                // флаг «каталог устарел»  
void     report_store_clear_dirty();
