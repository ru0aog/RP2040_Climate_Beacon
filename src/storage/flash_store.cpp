// ============================================================================  
// flash_store.cpp — транзакционное хранилище во Flash  
// ============================================================================  
//  
// Геометрия (RP2040-Zero, Flash 2 МБ, скетч занимает начало):  
//   Лог-окно:  FS_LOG_FLASH_OFF .. FS_STORE_XIP_BASE (512 КБ, append-only).  
//   Хранилище: последние FS_STORE_BYTES байт (5 объектов × 8 слотов × 4 КБ).  
//   На каждый тип объекта — FS_SLOTS слотов по одному сектору (4 КБ).  
//  
//   Слот:  
//     [0 .. len-1]        данные  
//     [DATA_MAX .. +3]    CRC32 данных  
//     [DATA_MAX+4 .. +7]  seq (поколение, монотонно растёт)  
//     [DATA_MAX+8]        valid flag: 0xA5 = слот валиден (пишется ПОСЛЕДНИМ)  
//  
//   Прерывание питания на любой стадии до записи valid → слот невалиден,  
//   при старте выбирается предыдущий валидный. Прерывание при erase —  
//   слот мусорный, valid не 0xA5 → пропускается.  
// ============================================================================  
  
#include "flash_store.h"  
#include "../diagnostics.h"
#include "../trx/core_sync.h"   // core_sync_park_core1 / core_sync_unpark_core1  
#include "file_manager.h"       // FmFileId, fm_file_data, fm_file_size  
#include <hardware/flash.h>  
#include <hardware/sync.h>  
#include <pico/flash.h>   // flash_safe_execute, flash_flush_cache  

// ----------------------------------------------------------------------------  
// Геометрия  
// ----------------------------------------------------------------------------  
#define FS_SECTOR_SIZE     FLASH_SECTOR_SIZE          // 4096  
#define FS_SLOTS           8                          // слотов на тип объекта  
#define FS_DATA_MAX        (FS_SECTOR_SIZE - 16)      // данные ≤ 4080 байт  
#define FS_OFF_CRC         FS_DATA_MAX  
#define FS_OFF_SEQ         (FS_DATA_MAX + 4)  
#define FS_OFF_VALID       (FS_DATA_MAX + 8)  
#define FS_VALID_MARK      0xA5  
  
// Хранилище: последние 5*8*4КБ = 160 КБ Flash      
#define FS_STORE_XIP_BASE  (XIP_BASE + PICO_FLASH_SIZE_BYTES - FS_STORE_BYTES)    
// FS_STORE_BYTES теперь в flash_store.h  
  
// Базовый XIP-адрес слота  
static inline uint32_t slot_addr(FlashObjType t, uint8_t slot) {  
  return FS_STORE_XIP_BASE  
       + ((uint32_t)t * FS_SLOTS + slot) * FS_SECTOR_SIZE;  
}  
  
// ----------------------------------------------------------------------------  
// Состояние  
// ----------------------------------------------------------------------------  
static uint32_t  s_seq[FOBJ_COUNT];        // последнее валидное поколение  
static int8_t    s_cur_slot[FOBJ_COUNT];   // слот последнего валидного, -1 = нет  
static volatile uint8_t s_requests = 0;    // битовая маска FlashReq    
static HwPassport s_passport;              // RAM-кэш паспорта    
// Лог — append-only окно FS_LOG_FLASH_OFF .. FS_STORE_XIP_BASE (512 КБ).  
// Заголовок окна (первые 8 байт первого сектора): [0..3] magic, [4..7] длина.  
static uint32_t s_log_len = 0;              // байт данных в окне  
#define FS_LOG_MAGIC     0x474F4C52UL       // 'RLOG'  
#define FS_LOG_HDR_LEN   8  
#define FS_LOG_XIP_BASE  (XIP_BASE + FS_LOG_FLASH_OFF)  
#define FS_LOG_CAPACITY  (FS_STORE_XIP_BASE - FS_LOG_XIP_BASE - FS_LOG_HDR_LEN)  
  
// ----------------------------------------------------------------------------  
// CRC32 (полином 0xEDB88320, как в V1)  
// ----------------------------------------------------------------------------  
static uint32_t crc32_buf(const uint8_t* d, uint32_t len) {  
  uint32_t crc = 0xFFFFFFFF;  
  for (uint32_t i = 0; i < len; i++) {  
    crc ^= d[i];  
    for (uint8_t b = 0; b < 8; b++)  
      crc = (crc >> 1) ^ (0xEDB88320 & -(int32_t)(crc & 1));  
  }  
  return ~crc;  
}  
  
// ----------------------------------------------------------------------------  
// Скан слотов при старте: новейший валидный по seq  
// ----------------------------------------------------------------------------  
static void scan_slots(FlashObjType t) {  
  s_seq[t] = 0;  
  s_cur_slot[t] = -1;  
  for (uint8_t s = 0; s < FS_SLOTS; s++) {  
    const uint8_t* p = (const uint8_t*)slot_addr(t, s);  
    if (p[FS_OFF_VALID] != FS_VALID_MARK) continue;  
    uint32_t seq;  
    memcpy(&seq, p + FS_OFF_SEQ, 4);  
    // Проверка CRC данных — длина хранится в первых 4 байтах данных  
    uint32_t len;  
    memcpy(&len, p, 4);  
    if (len > FS_DATA_MAX - 4) continue;  
    uint32_t crc;  
    memcpy(&crc, p + FS_OFF_CRC, 4);  
    if (crc32_buf(p, 4 + len) != crc) continue;  
    if (s_cur_slot[t] < 0 || (int32_t)(seq - s_seq[t]) > 0) {  
      s_seq[t] = seq;  
      s_cur_slot[t] = (int8_t)s;  
    }  
  }  
}  
  
void flash_store_init() {  
  for (uint8_t t = 0; t < FOBJ_COUNT; t++) scan_slots((FlashObjType)t);  
  memset(&s_passport, 0, sizeof(s_passport));  
  if (flash_store_read(FOBJ_HWPASSPORT, (uint8_t*)&s_passport,  
                       sizeof(s_passport)) == 0) {  
    // Паспорта нет — первый старт: нулевой, заполнит OCTEST  
  }  
  s_passport.boot_count++;    
  // Лог-окно: magic в заголовке валиден → длину находим сканом    
  // до первого полностью стёртого (0xFF) сектора.    
  {    
    const uint8_t* h = (const uint8_t*)FS_LOG_XIP_BASE;    
    uint32_t magic;    
    memcpy(&magic, h, 4);    
    s_log_len = 0;    
    if (magic == FS_LOG_MAGIC) {    
      for (uint32_t off = FS_LOG_HDR_LEN; off < FS_LOG_CAPACITY;    
           off += FS_SECTOR_SIZE) {    
        const uint8_t* sec = (const uint8_t*)FS_LOG_XIP_BASE + off;    
        bool erased = true;    
        for (uint32_t i = 0; i < FS_SECTOR_SIZE; i++)    
          if (sec[i] != 0xFF) { erased = false; break; }    
        if (erased) break;    
        s_log_len = off + FS_SECTOR_SIZE - FS_LOG_HDR_LEN;    
      }    
      // Хвост последнего непустого сектора может быть 0xFF —    
      // точную длину даёт скан по страницам внутри него:    
      while (s_log_len > 0 &&    
             ((const uint8_t*)FS_LOG_XIP_BASE)[FS_LOG_HDR_LEN + s_log_len - 1] == 0xFF)    
        s_log_len--;   // подрезать 0xFF-хвост (грубая оценка, см. ниже)    
    }    
  }    
  s_requests = 0;    
}    
  
// ----------------------------------------------------------------------------  
// Чтение: [0..3] длина, [4..] данные  
// ----------------------------------------------------------------------------  
uint32_t flash_store_read(FlashObjType t, uint8_t* buf, uint32_t buf_size) {  
  if (t >= FOBJ_COUNT || s_cur_slot[t] < 0) return 0;  
  const uint8_t* p = (const uint8_t*)slot_addr(t, s_cur_slot[t]);  
  uint32_t len;  
  memcpy(&len, p, 4);  
  if (len > buf_size || len > FS_DATA_MAX - 4) return 0;  
  memcpy(buf, p + 4, len);  
  return len;  
}  
  
// ----------------------------------------------------------------------------  
// FLASH-SAFE EXECUTE: стирание + запись сектора целиком из SRAM.  
// Все вызываемые функции — __not_in_flash_func; flash_range_* из SDK  
// сами выполняются в RAM при корректной сборке (PICO_COPY_TO_RAM либо  
// обёртка ниже). Прерывания запрещены на всю операцию.  
// ----------------------------------------------------------------------------  
 
static void __not_in_flash_func(do_flash_commit)(uint32_t offs,  
                                                 const uint8_t* image) {  
  flash_range_erase(offs, FS_SECTOR_SIZE);  
  flash_range_program(offs, image, FS_SECTOR_SIZE);  
}  
  
// Окно записи: Core 1 в RAM-спине (core_sync-протокол, НЕ multicore_lockout),  
// IRQ off, erase+program, flush cache, IRQ on, unpark.  
static bool flash_commit_sector(uint32_t flash_offs, const uint8_t* image) {      
  if (!core_sync_park_core1(100))         // парковка Core 1, таймаут 100 мс  
    return false;      
  uint32_t irq = save_and_disable_interrupts();    
  do_flash_commit(flash_offs, image);    
  flash_flush_cache();                    // сброс XIP-кэша ДО restore IRQ    
  restore_interrupts(irq);    
  core_sync_unpark_core1();    
  return true;    
}    
  
// ----------------------------------------------------------------------------  
// Запись объекта: следующий слот по кругу, seq+1  
// ----------------------------------------------------------------------------  
bool flash_store_write(FlashObjType t, const uint8_t* data, uint32_t len) {  
  if (t >= FOBJ_COUNT || len > FS_DATA_MAX - 4) return false;  
  if (millis() < 5000) {                    // boot-путь: записи запрещены  
    diag_event(EV_FLASH_ERROR, 0xFF);       // попытка записи на старте  
    return false;  
  }  
  
  // Образ сектора в RAM (стек/куча — SRAM, безопасно)  
  static uint8_t img[FS_SECTOR_SIZE];  
  memset(img, 0xFF, sizeof(img));  
  memcpy(img, &len, 4);  
  memcpy(img + 4, data, len);  
  uint32_t crc = crc32_buf(img, 4 + len);  
  memcpy(img + FS_OFF_CRC, &crc, 4);  
  uint32_t seq = s_seq[t] + 1;  
  memcpy(img + FS_OFF_SEQ, &seq, 4);  
  img[FS_OFF_VALID] = FS_VALID_MARK;   // в образе — последним по смыслу;  
                                       // физически пишется вместе с сектором,  
                                       // но при прерывании erase слот невалиден  
  
  uint8_t next = (s_cur_slot[t] < 0) ? 0 : (s_cur_slot[t] + 1) % FS_SLOTS;  
  uint32_t offs = slot_addr(t, next) - XIP_BASE;  
  
  if (!flash_commit_sector(offs, img)) {    
    diag_event(EV_FLASH_ERROR, 0xFE);     // парковка Core 1 не удалась    
    diag_count_flash_error();    
    return false;    
  }    
  
  // Верификация  
  const uint8_t* p = (const uint8_t*)slot_addr(t, next);  
  if (p[FS_OFF_VALID] != FS_VALID_MARK ||  
      crc32_buf(p, 4 + len) != crc) {  
    diag_event(EV_FLASH_ERROR, t);  
    diag_count_flash_error();  
    return false;  
  }  
  
  s_seq[t] = seq;  
  s_cur_slot[t] = (int8_t)next;  
  return true;  
}  
  
// ----------------------------------------------------------------------------  
// Очередь запросов и коммит  
// ----------------------------------------------------------------------------  
void flash_store_request(FlashReq req) {  
  s_requests |= (1u << req);  
}  
  
bool flash_store_pending() { return s_requests != 0; }  
  
// Внешние источники данных для коммита (заполняются file_manager/board_init)    
extern const uint8_t* fm_file_data(FmFileId id);   // данные файла в RAM-диске    
extern uint32_t       fm_file_size(FmFileId id);   // фактический размер    
extern const uint8_t* board_devices_table();  // DEVICES.TBL для FOBJ_DEVICES    
extern uint32_t       board_devices_table_len();    
    
bool flash_store_commit() {    
  bool ok = true;    
    
  if (s_requests & (1u << FREQ_CONFIG)) {    
    // Конфигурация = два файла по отдельным объектам    
    if (!flash_store_write(FOBJ_SET, fm_file_data(FM_SET), fm_file_size(FM_SET)))    
      ok = false;    
    if (!flash_store_write(FOBJ_TX,  fm_file_data(FM_TX),  fm_file_size(FM_TX)))    
      ok = false;    
    s_requests &= ~(1u << FREQ_CONFIG);    
  }    
  if (s_requests & (1u << FREQ_DEVICES)) {  
    if (!flash_store_write(FOBJ_DEVICES, board_devices_table(),  
                           board_devices_table_len()))  
      ok = false;  
    s_requests &= ~(1u << FREQ_DEVICES);  
  }  
  if (s_requests & (1u << FREQ_PASSPORT)) {    
    if (!flash_store_write(FOBJ_HWPASSPORT,    
                          (const uint8_t*)&s_passport, sizeof(s_passport)))  
      ok = false;    
    s_requests &= ~(1u << FREQ_PASSPORT);    
  }    
  // FREQ_LOG больше не используется: лог пишется напрямую через  
  // flash_log_append() в выделенное окно, без слотов и очереди.  
  return ok;    
}    
  
const HwPassport* flash_store_passport() { return &s_passport; }  
  
void flash_store_update_passport(const HwPassport* p) {  
  memcpy(&s_passport, p, sizeof(s_passport));  
  flash_store_request(FREQ_PASSPORT);  
}  

// Доступ к логу: данные читаются прямо из XIP-окна (RAM-кэша нет).  
const uint8_t* flash_store_log_data() {  
  return (const uint8_t*)FS_LOG_XIP_BASE + FS_LOG_HDR_LEN;  
}  
uint32_t flash_store_log_len()  { return s_log_len; }  
uint32_t flash_store_log_capacity() { return FS_LOG_CAPACITY; }  
  
// Дозапись страницы (256 байт) в окно — flash-safe, как flash_commit_sector.  
static bool __not_in_flash_func(do_log_program)(uint32_t offs,  
                                                const uint8_t* page) {  
  flash_range_program(offs, page, FLASH_PAGE_SIZE);  
}  
  
static bool log_program_page(uint32_t flash_offs, const uint8_t* page) {  
  if (!core_sync_park_core1(100)) return false;  
  uint32_t irq = save_and_disable_interrupts();  
  do_log_program(flash_offs, page);  
  flash_flush_cache();  
  restore_interrupts(irq);  
  core_sync_unpark_core1();  
  return true;  
}  
  
// Полное стирание окна + заголовок с len=0.  
bool flash_log_clear() {  
  static uint8_t img[FS_SECTOR_SIZE];    
  memset(img, 0xFF, sizeof(img));    
  uint32_t magic = FS_LOG_MAGIC;    
  memcpy(img, &magic, 4);   // только magic; длина не хранится    
  // Стираем всё окно по секторам  
  for (uint32_t off = FS_LOG_FLASH_OFF;  
       off < FS_STORE_XIP_BASE - XIP_BASE; off += FS_SECTOR_SIZE) {  
    if (!core_sync_park_core1(100)) return false;  
    uint32_t irq = save_and_disable_interrupts();  
    flash_range_erase(off, FS_SECTOR_SIZE);  
    flash_flush_cache();  
    restore_interrupts(irq);  
    core_sync_unpark_core1();  
  }  
  // Заголовок в первый сектор  
  if (!log_program_page(FS_LOG_FLASH_OFF, img)) return false;  
  s_log_len = 0;  
  return true;  
}  
  
// Дозапись в конец лога. Пишется целыми страницами 256 байт;  
// хвост последней страницы добивается 0xFF (flash пишет только 1→0).  
bool flash_log_append(const uint8_t* data, uint32_t len) {      
  if (millis() < 5000) {                    // core_sync ещё не готов      
    diag_event(EV_FLASH_ERROR, 0xFC);      
    return false;      
  }      
  // Окно не инициализировано (чистая Flash / мусор) — создать заголовок.    
  // Без этого данные пишутся, но после ребута скан не найдёт magic    
  // и лог будет потерян.    
  {    
    uint32_t magic;    
    memcpy(&magic, (const uint8_t*)FS_LOG_XIP_BASE, 4);    
    if (magic != FS_LOG_MAGIC) {    
      if (!flash_log_clear()) return false;    
    }    
  }    
  if (s_log_len + len > FS_LOG_CAPACITY) {      
    if (!flash_log_clear()) return false;   // окно полное — стереть и начать заново    
  }    
  uint8_t page[FLASH_PAGE_SIZE];  
  uint32_t done = 0;  
  while (done < len) {  
    uint32_t pos = FS_LOG_HDR_LEN + s_log_len + done;  
    uint32_t page_off = pos & ~(FLASH_PAGE_SIZE - 1);  
    uint32_t in_page  = pos - page_off;  
    uint32_t n = FLASH_PAGE_SIZE - in_page;  
    if (n > len - done) n = len - done;  
    memset(page, 0xFF, sizeof(page));  
    // Если пишем не с начала страницы — сохранить уже записанное начало  
    if (in_page)  
      memcpy(page, (const uint8_t*)(FS_LOG_XIP_BASE + page_off), in_page);  
    memcpy(page + in_page, data + done, n);  
    if (!log_program_page(FS_LOG_FLASH_OFF + page_off, page)) {  
      diag_event(EV_FLASH_ERROR, 0xFD);  
      diag_count_flash_error();  
      return false;  
    }  
    done += n;    
  }    
  s_log_len += len;    
  // Заголовок НЕ перезаписываем: страница 0 уже запрограммирована,    
  // повторная запись len невозможна (биты 0→1) и затёрла бы первые    
  // 248 байт данных. Длина восстанавливается сканом в flash_store_init.    
  return true;    
}  

