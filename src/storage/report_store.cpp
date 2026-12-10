// ============================================================================  
// report_store.cpp — кольцевое хранилище текстовых отчётов RPT_*.TXT во Flash  
//  
// Геометрия окна (FS_RPT_FLASH_OFF, 256 КБ, 64 сектора по 4 КБ):  
//   - один отчёт = один сектор: заголовок 32 Б + текст до RPT_TEXT_MAX;  
//   - 64 позиции; при авто-отчёте раз в сутки — ~2 месяца истории.  
//  
// Erase-ahead: сектор (s_write_sec + 1) % 64 всегда стёрт — запас на  
// отсрочку во время TX. При переполнении старейший отчёт стирается кольцом.  
//  
// Восстановление после ребута: скан всех секторов, валидация по  
// magic + len + CRC32 текста, s_write_sec = сектор после max(seq).  
//  
// Запись только через FLASH-SAFE EXECUTE: core1 припаркован, прерывания  
// выключены, код erase/program в SRAM (__not_in_flash_func).  
// ============================================================================  

#include "report_store.h"  
#include "flash_store.h"  
#include "../trx/core_sync.h"  
#include "../diagnostics.h"
#include "../rtc.h"          // rtc_epoch()
#include "../watchdog.h"     // wd_service()
#include <hardware/flash.h>  
#include <hardware/sync.h>  
#include <string.h>  
  
#define RS_XIP   (XIP_BASE + FS_RPT_FLASH_OFF)  
  
typedef struct {          // 32 Б ровно — RPT_HDR_SIZE    
  uint32_t magic;         // RPT_MAGIC    
  uint32_t seq;           // монотонный номер    
  uint32_t epoch;         // время генерации    
  char     name[12];      // "12-10_AA.TXT" (8.3, 12 символов БЕЗ NUL)    
  uint32_t len;           // длина текста ≤ RPT_TEXT_MAX    
  uint32_t crc32;         // CRC текста    
} RptHdr;    
  
static uint8_t  s_count;  
static uint32_t s_next_seq;  
static uint8_t  s_write_sec;    // сектор следующей записи [0..RPT_SECTORS)  
static bool     s_dirty;  
  
static uint32_t rs_crc32(const uint8_t* d, uint32_t n) {  
  uint32_t c = 0xFFFFFFFF;  
  while (n--) { c ^= *d++; for (int i = 0; i < 8; i++) c = (c >> 1) ^ (0xEDB88320 & -(c & 1)); }  
  return ~c;  
}  
  
static const RptHdr* rs_hdr(uint8_t sec) { return (const RptHdr*)(RS_XIP + (uint32_t)sec * FS_SECTOR_SIZE); }  
  
static bool rs_valid(const RptHdr* h) {  
  return h->magic == RPT_MAGIC && h->len <= RPT_TEXT_MAX &&  
         h->crc32 == rs_crc32((const uint8_t*)h + RPT_HDR_SIZE, h->len);  
}  
  
void __not_in_flash_func(rs_do_erase)(uint32_t off) {  
  flash_range_erase(FS_RPT_FLASH_OFF + off, FS_SECTOR_SIZE);  
}  
void __not_in_flash_func(rs_do_prog)(uint32_t off, const uint8_t* d) {  
  flash_range_program(FS_RPT_FLASH_OFF + off, d, FLASH_PAGE_SIZE);  
}  
  
static bool rs_erase_sec(uint8_t sec) {  
  if (!core_sync_park_core1(100)) return false;  
  uint32_t irq = save_and_disable_interrupts();  
  rs_do_erase((uint32_t)sec * FS_SECTOR_SIZE);  
  flash_flush_cache();  
  restore_interrupts(irq);  
  core_sync_unpark_core1();  
  return true;  
}  
  
// Запись сектора страницами по 256 Б (buf — полный сектор 4 КБ в RAM)  
static bool rs_write_sec(uint8_t sec, const uint8_t* buf) {  
  if (!core_sync_park_core1(100)) return false;  
  uint32_t irq = save_and_disable_interrupts();  
  for (uint32_t p = 0; p < FS_SECTOR_SIZE; p += FLASH_PAGE_SIZE)  
    rs_do_prog((uint32_t)sec * FS_SECTOR_SIZE + p, buf + p);  
  flash_flush_cache();  
  restore_interrupts(irq);  
  core_sync_unpark_core1();  
  return true;  
}  
  
void report_store_init() {  
  s_count = 0; s_next_seq = 0; s_write_sec = 0; s_dirty = false;  
  uint32_t max_seq = 0; bool found = false;  
  for (uint8_t s = 0; s < RPT_SECTORS; s++) {  
    const RptHdr* h = rs_hdr(s);  
    if (!rs_valid(h)) continue;  
    s_count++;  
    if (!found || (int32_t)(h->seq - max_seq) > 0) { max_seq = h->seq; s_write_sec = (s + 1) % RPT_SECTORS; found = true; }  
  }
  s_next_seq = max_seq + 1;
  // erase-ahead: следующий сектор должен быть стёрт.
  // На boot core1 ещё не запущен — park вернётся сразу, erase безопасен.
  const RptHdr* nx = rs_hdr(s_write_sec);
  if (nx->magic != 0xFFFFFFFF) rs_erase_sec(s_write_sec);
}

bool report_store_append(const char name83[12], const uint8_t* text, uint32_t len) {  
  if (!text || len == 0 || len > RPT_TEXT_MAX) return false;  
  static uint8_t buf[FS_SECTOR_SIZE];          // 4 КБ статик — не стек  
  memset(buf, 0xFF, sizeof(buf));  
  RptHdr* h = (RptHdr*)buf;  
  h->magic = RPT_MAGIC;  
  h->seq   = s_next_seq;  
  h->epoch = rtc_epoch();  
  memcpy(h->name, name83, 12);   // имя ровно 12 символов, БЕЗ NUL — как в FAT dir  
  h->len   = len;  
  h->crc32 = rs_crc32(text, len);  
  memcpy(buf + RPT_HDR_SIZE, text, len);  
  
  // Страховка: сектор записи должен быть стёрт (erase-ahead мог не выполниться)  
  if (rs_hdr(s_write_sec)->magic != 0xFFFFFFFF && !rs_erase_sec(s_write_sec)) {  
    diag_event(EV_FLASH_ERROR, 0x12); return false;  
  }  
  if (!rs_write_sec(s_write_sec, buf)) { diag_event(EV_FLASH_ERROR, 0x11); return false; }    
  s_write_sec = (s_write_sec + 1) % RPT_SECTORS;    
  s_next_seq++;    
  if (s_count < RPT_SECTORS) s_count++;    
  if (!rs_erase_sec(s_write_sec))              // erase-ahead в той же сессии    
    diag_event(EV_FLASH_ERROR, 0x13);          // не фатально: страховка выше покроет    
  s_dirty = true;    
  return true;    
}  
  
// k-й от старейшего: собрать валидные сектора, отсортировать по seq вставкой  
bool report_store_get(uint8_t k, char name83[12], uint32_t* epoch,  
                      const uint8_t** text, uint32_t* len) {  
  uint8_t order[RPT_SECTORS]; uint8_t n = 0;  
  for (uint8_t s = 0; s < RPT_SECTORS; s++) if (rs_valid(rs_hdr(s))) order[n++] = s;  
  // сортировка по seq (вставками, n ≤ 64)  
  for (uint8_t i = 1; i < n; i++)  
    for (int8_t j = i - 1; j >= 0 && (int32_t)(rs_hdr(order[j])->seq - rs_hdr(order[j+1])->seq) > 0; j--)  
      { uint8_t t = order[j]; order[j] = order[j+1]; order[j+1] = t; }  
  if (k >= n) return false;  
  const RptHdr* h = rs_hdr(order[k]);  
  memcpy(name83, h->name, 12);  
  *epoch = h->epoch; *text = (const uint8_t*)h + RPT_HDR_SIZE; *len = h->len;  
  return true;  
}  
  
uint8_t report_store_count() { return s_count; }  
bool report_store_dirty() { return s_dirty; }  
void report_store_clear_dirty() { s_dirty = false; }  
  
void report_store_wipe() {      
  for (uint8_t s = 0; s < RPT_SECTORS; s++) {      
    rs_erase_sec(s);      
    wd_report(WD_CH_MAIN_LOOP);   // отчёт прогресса: канал 0 не «зависает»      
    wd_service();                 // теперь кормление пройдёт — все каналы в дедлайне      
  }      
  s_count = 0; s_next_seq = 0; s_write_sec = 0; s_dirty = true;      
}    

