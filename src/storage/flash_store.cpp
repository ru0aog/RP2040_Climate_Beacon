// ============================================================================  
// flash_store.cpp — транзакционное хранилище во Flash  
// ============================================================================  
//  
// Геометрия (RP2040-Zero, Flash 2 МБ, скетч занимает начало):  
//   Хранилище — последние FLASH_STORE_BYTES байт Flash.  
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
  
// Хранилище: последние 4*8*4КБ = 128 КБ Flash    
#define FS_STORE_BYTES     (FOBJ_COUNT * FS_SLOTS * FS_SECTOR_SIZE)    
#define FS_STORE_XIP_BASE  (XIP_BASE + PICO_FLASH_SIZE_BYTES - FS_STORE_BYTES)  
  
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
static uint8_t  s_log_data[FS_DATA_MAX - 4];  // RAM-кэш LOG.TXT (≤4076 байт)    
static uint32_t s_log_len = 0;    
  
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
  s_log_len = flash_store_read(FOBJ_LOG, s_log_data, sizeof(s_log_data));    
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
  if (s_requests & (1u << FREQ_LOG)) {    
    if (!flash_store_write(FOBJ_LOG, s_log_data, s_log_len))    
      ok = false;    
    s_requests &= ~(1u << FREQ_LOG);    
  }    
  return ok;    
}    
  
const HwPassport* flash_store_passport() { return &s_passport; }  
  
void flash_store_update_passport(const HwPassport* p) {  
  memcpy(&s_passport, p, sizeof(s_passport));  
  flash_store_request(FREQ_PASSPORT);  
}  

// Доступ к логу (RAM-кэш, персистентность через FREQ_LOG + commit).  
const uint8_t* flash_store_log_data() { return s_log_data; }  
uint32_t       flash_store_log_len()  { return s_log_len; }  
  
void flash_store_update_log(const uint8_t* data, uint32_t len) {  
  if (len > sizeof(s_log_data)) len = sizeof(s_log_data);  
  // Данные не изменились → запрос не ставим: лишняя запись во Flash  
  // не нужна (случай fm_init: загрузили из FOBJ_LOG и тут же  
  // перезаписали бы тем же содержимым).  
  if (len == s_log_len && (len == 0 || !memcmp(s_log_data, data, len)))  
    return;  
  memcpy(s_log_data, data, len);  
  s_log_len = len;  
  flash_store_request(FREQ_LOG);  
}  

