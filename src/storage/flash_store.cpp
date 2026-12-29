// ============================================================================  
// src/storage/flash_store.cpp — транзакционное хранилище во Flash  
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
#include "../watchdog.h"
#include "../trx/core_sync.h"   // core_sync_park_core1 / core_sync_unpark_core1
#include "file_manager.h"       // FmFileId, fm_file_data, fm_file_size
#include <hardware/flash.h>
#include <hardware/sync.h>
#include <pico/flash.h>   // flash_safe_execute, flash_flush_cache

// ----------------------------------------------------------------------------  
// Геометрия  
// ----------------------------------------------------------------------------  
// FS_SECTOR_SIZE / FS_SLOTS — в flash_store.h
#define FS_DATA_MAX        (FS_SECTOR_SIZE - 16)      // данные ≤ 4080 байт
#define FS_OFF_CRC         FS_DATA_MAX
#define FS_OFF_SEQ         (FS_DATA_MAX + 4)
#define FS_OFF_VALID       (FS_DATA_MAX + 8)
#define FS_VALID_MARK      0xA5

extern "C" char __flash_binary_end;

static uint32_t s_flash_bytes = PICO_FLASH_SIZE_BYTES;
static uint8_t  s_pic_slots   = 1u;

static uint32_t fw_safe_end_off(void) {
  uint32_t end_addr = (uint32_t)&__flash_binary_end;
  uint32_t off = (end_addr > XIP_BASE) ? (end_addr - XIP_BASE) : 0x0A8000UL;
  return (off + FS_SECTOR_SIZE - 1u) & ~(FS_SECTOR_SIZE - 1u);
}

uint32_t flash_detected_bytes(void) { return s_flash_bytes; }
uint32_t flash_store_region_off(void) { return (uint32_t)PICO_FLASH_SIZE_BYTES - FS_STORE_BYTES; }
uint32_t flash_log_region_off(void)   { return flash_store_region_off() - FS_LOG_FLASH_LEN; }


// Базовый XIP-адрес слота (в конце реально обнаруженного чипа Flash)
static inline uint32_t slot_addr(FlashObjType t, uint8_t slot) {  
  return XIP_BASE + flash_store_region_off()
       + ((uint32_t)t * FS_SLOTS + slot) * FS_SECTOR_SIZE;  
}  
  
// ----------------------------------------------------------------------------  
// Состояние  
// ----------------------------------------------------------------------------  
static uint32_t  s_seq[FOBJ_COUNT];        // последнее валидное поколение  
static int8_t    s_cur_slot[FOBJ_COUNT];   // слот последнего валидного, -1 = нет  
static volatile uint8_t s_requests = 0;    // битовая маска FlashReq    
static HwPassport s_passport;              // RAM-кэш паспорта      
// Лог-окно FS_LOG_FLASH_OFF обслуживает log_ring.cpp —    
// здесь состояния лога нет.    
  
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
  
static uint32_t detect_jedec_flash_bytes(void) {
  // Аппаратное заворачивание адреса XIP_NOCACHE_NOALLOC_BASE (0x13000000):
  // на 2 МБ чипе base + 2МБ зеркалирует boot2; на 4 МБ — base + 4МБ и т.д.
  const uint8_t* base = (const uint8_t*)XIP_NOCACHE_NOALLOC_BASE;
  const uint32_t sizes[] = {
    2UL * 1024UL * 1024UL,
    4UL * 1024UL * 1024UL,
    8UL * 1024UL * 1024UL
  };
  for (uint8_t i = 0; i < 3; i++) {
    if (memcmp(base, base + sizes[i], 64) == 0) return sizes[i];
  }
  return 16UL * 1024UL * 1024UL;
}

void flash_store_init() {  
  s_flash_bytes = detect_jedec_flash_bytes(); // сохраняем реальный объём чипа для диагностики
  uint32_t log_off = flash_log_region_off();
  uint32_t fw_end  = fw_safe_end_off();
  s_pic_slots = (log_off >= fw_end + FS_PIC_SLOT_LEN) ? 1u : 0u;
  for (uint8_t t = 0; t < FOBJ_COUNT; t++) scan_slots((FlashObjType)t);  
  memset(&s_passport, 0, sizeof(s_passport));  
  if (flash_store_read(FOBJ_HWPASSPORT, (uint8_t*)&s_passport,  
                       sizeof(s_passport)) == 0) {  
    // Паспорта нет — первый старт: нулевой, заполнит OCTEST  
  }  
  s_passport.boot_count++;      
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

// ----------------------------------------------------------------------------
// Слоты картинок SSTV (1 слот на 2 МБ Flash, 3 слота на >=4 МБ; до 640x496 24-bit)
// ----------------------------------------------------------------------------
uint8_t  flash_pic_slot_count(void) { return s_pic_slots; }
uint32_t flash_pic_region_off(void) {
  return flash_log_region_off() - (uint32_t)s_pic_slots * FS_PIC_SLOT_LEN;
}

const uint8_t* flash_pic_xip_ptr(uint8_t slot) {
  if (slot >= s_pic_slots) slot = 0;
  return (const uint8_t*)(XIP_BASE + flash_pic_region_off() + (uint32_t)slot * FS_PIC_SLOT_LEN);
}

bool flash_pic_get_info(uint8_t slot, uint16_t* out_w, uint16_t* out_h, uint32_t* out_file_sz) {
  if (slot >= s_pic_slots) return false;
  const uint8_t* p = flash_pic_xip_ptr(slot);
  if (p[0] != 'B' || p[1] != 'M') return false;
  uint32_t fsz = 0, off = 0;
  int32_t w = 0, h = 0;
  uint16_t bpp = 0;
  memcpy(&fsz, p + 2, 4);
  memcpy(&off, p + 10, 4);
  memcpy(&w,   p + 18, 4);
  memcpy(&h,   p + 22, 4);
  memcpy(&bpp, p + 28, 2);
  int32_t ah = (h < 0) ? -h : h;
  if (w < 16 || w > (int32_t)FS_PIC_MAX_W || ah < 16 || ah > (int32_t)FS_PIC_MAX_H || bpp != 24u) {
    return false;
  }
  uint32_t stride = (((uint32_t)w * 3u) + 3u) & ~3u;
  uint32_t need   = off + stride * (uint32_t)ah;
  if (off < 54u || off > 256u || fsz < need || need > FS_PIC_SLOT_LEN) return false;
  if (out_w) *out_w = (uint16_t)w;
  if (out_h) *out_h = (uint16_t)ah;
  if (out_file_sz) *out_file_sz = fsz;
  return true;
}

bool flash_pic_is_valid(uint8_t slot) {
  return flash_pic_get_info(slot, nullptr, nullptr, nullptr);
}

static void __not_in_flash_func(do_flash_erase_only)(uint32_t offs, uint32_t bytes) {
  flash_range_erase(offs, bytes);
}

static void __not_in_flash_func(do_flash_program_only)(uint32_t offs, const uint8_t* image) {
  flash_range_program(offs, image, FS_SECTOR_SIZE);
}

bool flash_pic_erase_sectors(uint8_t slot, uint16_t sec_count) {
  if (slot >= s_pic_slots || sec_count == 0 || sec_count > FS_PIC_SECTORS) return false;
  uint32_t offs = flash_pic_region_off() + (uint32_t)slot * FS_PIC_SLOT_LEN;
  if (offs < fw_safe_end_off()) return false;
  if (!core_sync_park_core1(100)) return false;
  uint32_t irq = save_and_disable_interrupts();
  do_flash_erase_only(offs, (uint32_t)sec_count * FS_SECTOR_SIZE);
  flash_flush_cache();
  restore_interrupts(irq);
  core_sync_unpark_core1();
  wd_report(WD_CH_MAIN_LOOP);
  return true;
}

bool flash_pic_program_sector(uint8_t slot, uint16_t sec_idx, const uint8_t* data4k) {
  if (slot >= s_pic_slots || sec_idx >= FS_PIC_SECTORS || !data4k) return false;
  uint32_t offs = flash_pic_region_off() + (uint32_t)slot * FS_PIC_SLOT_LEN + (uint32_t)sec_idx * FS_SECTOR_SIZE;
  if (offs < fw_safe_end_off()) return false;
  if (!core_sync_park_core1(100)) return false;
  uint32_t irq = save_and_disable_interrupts();
  do_flash_program_only(offs, data4k);
  flash_flush_cache();
  restore_interrupts(irq);
  core_sync_unpark_core1();
  wd_report(WD_CH_MAIN_LOOP);
  return true;
}

bool flash_pic_write_sector(uint8_t slot, uint16_t sec_idx, const uint8_t* data4k) {
  if (slot >= s_pic_slots || sec_idx >= FS_PIC_SECTORS || !data4k) return false;
  uint32_t offs = flash_pic_region_off() + (uint32_t)slot * FS_PIC_SLOT_LEN + (uint32_t)sec_idx * FS_SECTOR_SIZE;
  if (offs < fw_safe_end_off()) return false; // защита области прошивки
  if (!flash_commit_sector(offs, data4k)) {
    diag_event(EV_FLASH_ERROR, 0xFD);
    diag_count_flash_error();
    return false;
  }
  wd_report(WD_CH_MAIN_LOOP);
  return true;
}


