// ============================================================================  
// file_manager.cpp — FAT12 RAM-диск + TinyUSB MSC  
// Перенос и адаптация file_manager.cpp из RP2040_beaconV1.  
// ============================================================================  
  
#include "file_manager.h"  
#include "flash_store.h"  
#include "../diagnostics.h"  
#include "../beacon_state.h"
#include "shem_gif.h"          // const uint8_t shem_gif[] / shem_gif_len  
#include <Adafruit_TinyUSB.h>  

static void fm_dir_set_size(FmFileId id, uint32_t size);  
static void fm_write_defaults();  

// ----------------------------------------------------------------------------  
// Таблица файлов — единственное место раскладки данных  
// Кластеры: SET=2..9 (8), TX=10..17 (8), README=18..37 (20),      
//           SHEM=38..117 (80), DEVICES=118..121 (4), LOG=122..129 (8)      
// SET/TX: 8 кластеров, но max_size = 4076 — гарантия записи в слот Flash    
// (FS_DATA_MAX - 4 = 4076; файл больше молча не сохранился бы)    
static const FmFile s_files[FM_FILE_COUNT] = {      
  { "SET     TXT",   2,   8,   4076,    false },   // FM_SET      
  { "TX      TXT",  10,   8,   4076,    false },   // FM_TX      
  { "README  TXT",  18,  20,  20 * 512, true  },   // FM_README    
  { "SHEM    GIF",  38,  80,  80 * 512, true  },   // FM_SHEM    
  { "DEVICES TBL", 118,   4,   4 * 512, false },   // FM_DEVICES    
  { "LOG     TXT", 122,   8,   4076,    true  },   // FM_LOG — read-only, ≤4076 (слот FOBJ_LOG)  
};    
  
// ----------------------------------------------------------------------------  
// Состояние  
// ----------------------------------------------------------------------------  
// RAM только под то, что реально изменяется + метаданные FAT.  
// README/SHEM/LOG синтезируются в msc_read_cb — копий в RAM нет.  
static uint8_t  s_meta[5 * FM_SECTOR_SIZE];       // boot + FAT + каталог (LBA 0..4)  
static uint8_t  s_set[8 * FM_SECTOR_SIZE];        // SET.TXT     (кластеры 2..9)  
static uint8_t  s_tx[8 * FM_SECTOR_SIZE];         // TX.TXT      (кластеры 10..17)  
static uint8_t  s_devices[4 * FM_SECTOR_SIZE];    // DEVICES.TBL (кластеры 118..121)    
// LOG.TXT — RAM-буфера нет: данные в append-окне Flash (FS_LOG_FLASH_OFF, 512 КБ),    
// читаются через flash_store_log_data() (XIP-указатель), пишутся flash_log_append().    
static Adafruit_USBD_MSC usb_msc;    
  
volatile bool     pc_file_written      = false;    
volatile uint8_t  pc_written_regions   = 0;    
volatile uint32_t last_msc_write_time  = 0;    
static   bool     s_ready              = false;   // диск "вставлен" для хоста  
  
#define FM_PC_QUIET_MS   800    // дебаунс: покой после последней записи ПК  
  
// ----------------------------------------------------------------------------  
// Утилиты FAT12  
// ----------------------------------------------------------------------------  
static void set_fat12_entry(uint32_t fat_off, uint16_t cluster, uint16_t val) {    
  uint32_t i = fat_off + cluster + cluster / 2;    
  if (cluster & 1) {    
    s_meta[i]   = (s_meta[i] & 0x0F) | ((val << 4) & 0xF0);    
    s_meta[i+1] = val >> 4;    
  } else {    
    s_meta[i]   = val & 0xFF;    
    s_meta[i+1] = (s_meta[i+1] & 0xF0) | ((val >> 8) & 0x0F);    
  }    
}    
  
// Сектор ↔ кластер: сектор = 5 + (cluster - 2)  
static uint32_t cluster_to_sector(uint16_t cl) { return 5 + (cl - 2); }  

// Буфер данных файла (NULL для README/SHEM — они только в прошивке)  
static uint8_t* file_data_ptr(FmFileId id) {  
  switch (id) {  
    case FM_SET:     return s_set;  
    case FM_TX:      return s_tx;  
    case FM_DEVICES: return s_devices;    
    case FM_LOG:     return (uint8_t*)flash_store_log_data();  // XIP, read-only    
    default:         return nullptr;   // FM_README, FM_SHEM — синтез из rodata  
  }  
}  

// Регион файла по LBA → бит маски  
static uint8_t region_mask_for_lba(uint32_t lba) {  
  if (lba < 5) return FM_REGION_FAT;  
  for (uint8_t f = 0; f < FM_FILE_COUNT; f++) {  
    uint32_t first = cluster_to_sector(s_files[f].first_cluster);  
    uint32_t last  = first + s_files[f].clusters - 1;  
    if (lba >= first && lba <= last) {    
      if (s_files[f].read_only) return FM_REGION_READONLY;    
      switch (f) {    
        case FM_SET:     return FM_REGION_SET;    
        case FM_TX:      return FM_REGION_TX;    
        case FM_DEVICES: return FM_REGION_DEVICES;    
        case FM_LOG:     return FM_REGION_LOG;    
        default:         return FM_REGION_READONLY;    
      }    
    }  
  }  
  return FM_REGION_FAT;  
}  
  
// ----------------------------------------------------------------------------  
// Генерация диска по умолчанию  
// ----------------------------------------------------------------------------  
static void dir_entry(uint8_t* e, const char* name, uint16_t cl, uint32_t size) {  
  memset(e, 0, 32);  
  memcpy(e, name, 11);  
  e[11] = 0x20;                          // атрибут: архивный  
  e[26] = cl & 0xFF; e[27] = cl >> 8;    // первый кластер  
  e[28] = size & 0xFF; e[29] = (size >> 8) & 0xFF;  
  e[30] = (size >> 16) & 0xFF; e[31] = (size >> 24) & 0xFF;  
}  
  
static void fm_build_default_disk() {    
  memset(s_meta, 0, sizeof(s_meta));    
  memset(s_set, 0, sizeof(s_set));    
  memset(s_tx, 0, sizeof(s_tx));    
  memset(s_devices, 0, sizeof(s_devices));      
  
  // --- Сектор 0: boot ---  
  s_meta[0] = 0xEB; s_meta[1] = 0x3C; s_meta[2] = 0x90;  
  memcpy(&s_meta[3], "MSDOS5.0", 8);  
  s_meta[11] = FM_SECTOR_SIZE & 0xFF; s_meta[12] = FM_SECTOR_SIZE >> 8;  
  s_meta[13] = 1;                       // секторов на кластер  
  s_meta[14] = 1; s_meta[15] = 0;     // резервных секторов  
  s_meta[16] = 1;                       // число FAT  
  s_meta[17] = 48; s_meta[18] = 0;    // записей каталога  
  s_meta[19] = FM_SECTOR_COUNT & 0xFF; s_meta[20] = FM_SECTOR_COUNT >> 8;  
  s_meta[21] = 0xF8;                    // media descriptor  
  s_meta[22] = 1; s_meta[23] = 0;     // секторов на FAT  
  s_meta[510] = 0x55; s_meta[511] = 0xAA;  
  
  // --- Сектор 1: FAT12 ---  
  uint32_t fat = FM_SECTOR_SIZE;  
  s_meta[fat+0] = 0xF8; s_meta[fat+1] = 0xFF; s_meta[fat+2] = 0xFF;  
  for (uint8_t f = 0; f < FM_FILE_COUNT; f++) {  
    for (uint16_t c = s_files[f].first_cluster;  
         c < s_files[f].first_cluster + s_files[f].clusters - 1; c++)  
      set_fat12_entry(fat, c, c + 1);  
    set_fat12_entry(fat, s_files[f].first_cluster + s_files[f].clusters - 1, 0xFFF);  
  }  
  
  // --- Сектора 2..4: каталог ---  
  uint8_t* dir = &s_meta[2 * FM_SECTOR_SIZE];  
  for (uint8_t f = 0; f < FM_FILE_COUNT; f++)  
    dir_entry(&dir[f * 32], s_files[f].name, s_files[f].first_cluster, 0);  
  
  // --- Содержимое по умолчанию ---  
  fm_write_defaults();  
}  
  
// Заполнение файлов содержимым по умолчанию (генераторы в config_parser)  
extern void fm_default_set_txt(uint8_t* buf, uint32_t* len);    
extern void fm_default_tx_txt(uint8_t* buf, uint32_t* len);    
extern void fm_default_readme_txt(uint8_t* buf, uint32_t* len);    
extern void fm_default_devices(uint8_t* buf, uint32_t* len);    
extern void fm_default_log(uint8_t* buf, uint32_t* len);
extern const uint8_t* fm_readme_data(uint32_t* len);   // README из rodata    
  
static void fm_write_defaults() {    
  uint8_t* d; uint32_t len = 0;    
    
  d = file_data_ptr(FM_SET);    
  fm_default_set_txt(d, &len);  fm_dir_set_size(FM_SET, len);    
    
  d = file_data_ptr(FM_TX);    
  fm_default_tx_txt(d, &len);   fm_dir_set_size(FM_TX, len);    
    
  // README/SHEM — не хранятся: размер в каталоге = размер источника  
  fm_default_readme_txt(nullptr, &len);   // генератор должен уметь len-only  
  fm_dir_set_size(FM_README, len);    
  fm_dir_set_size(FM_SHEM, shem_gif_len);    
    
  d = file_data_ptr(FM_DEVICES);    
  fm_default_devices(d, &len); fm_dir_set_size(FM_DEVICES, len);    
    
  // LOG — размер в каталоге = реальная длина лога во Flash-окне.    
  // Если окно пустое (первый старт) — записать заголовок по умолчанию.    
  len = flash_store_log_len();      
  if (len == 0) {      
    uint8_t hdr[128];      
    fm_default_log(hdr, &len);      
    flash_log_append(hdr, len);      
    len = flash_store_log_len();   // фактическая длина после append  
  }      
  if (len > s_files[FM_LOG].max_size) len = s_files[FM_LOG].max_size;  
  fm_dir_set_size(FM_LOG, len);          
}                                      // <-- закрыть fm_write_defaults  
  
// Обновить размер файла в записи каталога    
static void fm_dir_set_size(FmFileId id, uint32_t size) {  
  uint8_t* e = &s_meta[2 * FM_SECTOR_SIZE + id * 32];    
  e[28] = size & 0xFF; e[29] = (size >> 8) & 0xFF;  
  e[30] = (size >> 16) & 0xFF; e[31] = (size >> 24) & 0xFF;  
}  
  
// ----------------------------------------------------------------------------  
// MSC callbacks — ТОЛЬКО копия в RAM + флаги. Никакого Flash здесь.  
// ----------------------------------------------------------------------------  
static int32_t msc_read_cb(uint32_t lba, void* buf, uint32_t bufsize) {    
  if (lba >= FM_SECTOR_COUNT) return -1;    
    
  // Метаданные: boot + FAT + каталог    
  if (lba < 5) {    
    memcpy(buf, &s_meta[lba * FM_SECTOR_SIZE], bufsize);    
    return bufsize;    
  }    
    
  // Файловые регионы: записываемые — из RAM, read-only — синтез    
  for (uint8_t f = 0; f < FM_FILE_COUNT; f++) {    
    uint32_t first = cluster_to_sector(s_files[f].first_cluster);    
    uint32_t last  = first + s_files[f].clusters - 1;    
    if (lba < first || lba > last) continue;    
    
    uint32_t off = (lba - first) * FM_SECTOR_SIZE;      
    if (f == FM_LOG) {                        // LOG — из Flash-окна, по реальной длине  
      uint32_t llen = flash_store_log_len();  
      const uint8_t* ld = flash_store_log_data();  
      if (off < llen) {  
        uint32_t n = llen - off; if (n > bufsize) n = bufsize;  
        memcpy(buf, ld + off, n);  
        memset((uint8_t*)buf + n, 0, bufsize - n);  
      } else memset(buf, 0, bufsize);  
    } else {  
      uint8_t* d = file_data_ptr((FmFileId)f);  
      if (d) {                                // SET/TX/DEVICES — из RAM  
        memcpy(buf, d + off, bufsize);  
      } else if (f == FM_README) {            // README — из rodata  
        uint32_t rlen; const uint8_t* r = fm_readme_data(&rlen);  
        if (off < rlen) {  
          uint32_t n = rlen - off;  
          if (n > bufsize) n = bufsize;  
          memcpy(buf, r + off, n);  
          if (n < bufsize) memset((uint8_t*)buf + n, 0, bufsize - n);  
        } else {  
          memset(buf, 0, bufsize);  
        }  
      } else {                                // SHEM.GIF — из rodata  
        if (off < shem_gif_len) {  
          uint32_t n = shem_gif_len - off;  
          if (n > bufsize) n = bufsize;  
          memcpy(buf, shem_gif + off, n);  
          memset((uint8_t*)buf + n, 0, bufsize - n);  
        } else {  
          memset(buf, 0, bufsize);  
        }  
      }  
    }  
    return bufsize;                           // регион найден — сектор отдан  
  }                                           // конец for (uint8_t f ...)  
  
  memset(buf, 0, bufsize);                    // LBA вне всех файлов — нули  
  return bufsize;  
}  
  
static int32_t msc_write_cb(uint32_t lba, uint8_t* buf, uint32_t bufsize) {  
  if (lba >= FM_SECTOR_COUNT) return -1;  
  last_msc_write_time = millis();    
  rt.usb_connected = true;    
    
  uint32_t last_lba = lba + bufsize / FM_SECTOR_SIZE - 1;    
  for (uint32_t s = lba; s <= last_lba; s++)    
    pc_written_regions |= region_mask_for_lba(s);    
    
  // Физическая запись — только в записываемые регионы;    
  // read-only (README/SHEM/LOG) и метаданные FAT проглатываем с OK,    
  // как в референсе af_fm.cpp — хост не получает ошибку.    
  for (uint32_t s = lba; s <= last_lba; s++) {    
    if (s < 5) continue;                       // boot/FAT/каталог — не трогаем    
    for (uint8_t f = 0; f < FM_FILE_COUNT; f++) {    
      uint32_t first = cluster_to_sector(s_files[f].first_cluster);    
      uint32_t last  = first + s_files[f].clusters - 1;    
      if (s < first || s > last) continue;    
      uint8_t* d = file_data_ptr((FmFileId)f);      
      if (d && !s_files[f].read_only)          // read-only (README/SHEM/LOG) — проглатываем    
        memcpy(d + (s - first) * FM_SECTOR_SIZE,    
               buf + (s - lba) * FM_SECTOR_SIZE, FM_SECTOR_SIZE);    
      break;    
    }    
  }    
    
  // Правка SET/TX/DEVICES → аварийный стоп передачи    
  if (pc_written_regions & (FM_REGION_SET | FM_REGION_TX | FM_REGION_DEVICES)) {    
    pc_file_written = true;    
    beacon_request_tx_stop(TX_STOP_CONFIG);    
  }    
  return bufsize;      
}    
    
static void msc_flush_cb(void) {    
  // SYNCHRONIZE CACHE — только фиксируем время; коммит делает fm_update()  
  last_msc_write_time = millis();  
}  
  
// ----------------------------------------------------------------------------  
// API  
// ----------------------------------------------------------------------------  
void fm_msc_register() {  
  // Дескрипторы MSC — до энумерации хостом; диск пока "не вставлен"  
  usb_msc.setID("RU0AOG", "ClimateBeacon", "1.0");      
  usb_msc.setCapacity(FM_SECTOR_COUNT, FM_SECTOR_SIZE);      
  usb_msc.setReadWriteCallback(msc_read_cb, msc_write_cb, msc_flush_cb);      
  usb_msc.begin();      
  usb_msc.setUnitReady(false);  
}  
  
void fm_init() {      
  fm_build_default_disk();          // сначала дефолт — гарантированная структура    
    
  // Перезаписываем файлы сохранёнными копиями из Flash (если есть)    
  static uint8_t buf[8 * 512];      // макс. размер SET/TX/DEVICES    
  uint32_t n;    
  if ((n = flash_store_read(FOBJ_SET, buf, sizeof(buf))) > 0)    
    fm_file_write(FM_SET, buf, n);    
  if ((n = flash_store_read(FOBJ_TX, buf, sizeof(buf))) > 0)    
    fm_file_write(FM_TX, buf, n);    
  if ((n = flash_store_read(FOBJ_DEVICES, buf, sizeof(buf))) > 0)        
    fm_file_write(FM_DEVICES, buf, n);        
  // LOG — уже во Flash-окне, загружать нечего; размер в каталоге    
  // выставлен в fm_write_defaults() через flash_store_log_len().    
      
  fm_set_ready();  
}      
  
void fm_update() {  
  // Дебаунс: ПК писал и наступил покой → коммит конфигурации  
  if (pc_written_regions == 0) return;  
  if (millis() - last_msc_write_time < FM_PC_QUIET_MS) return;  
  
 
  // Новое поколение конфигурации → применение в CONFIG_UPDATE    
  if (pc_written_regions & (FM_REGION_SET | FM_REGION_TX | FM_REGION_DEVICES)) {    
    rt.config_generation++;    
    rt.config_pending = true;    
  }    
    
  if (pc_written_regions & (FM_REGION_SET | FM_REGION_TX))    
    flash_store_request(FREQ_CONFIG);    // SET.TXT + TX.TXT → Flash (из loop!)    
  if (pc_written_regions & FM_REGION_DEVICES)    
    flash_store_request(FREQ_DEVICES);   // DEVICES.TBL → Flash    
  pc_written_regions = 0;  
  pc_file_written = false;  
  diag_event(EV_CONFIG_CHANGED, 0);  
}  
  
const uint8_t* fm_file_data(FmFileId id) {    
  return file_data_ptr(id);   // NULL для README/SHEM — у них нет RAM-буфера    
}    
    
uint32_t fm_file_size(FmFileId id) {    
  const uint8_t* e = &s_meta[2 * FM_SECTOR_SIZE + id * 32];    
  return e[28] | (e[29] << 8) | ((uint32_t)e[30] << 16) | ((uint32_t)e[31] << 24);    
}    
    
void fm_file_write(FmFileId id, const uint8_t* data, uint32_t len) {          
  if (s_files[id].read_only) return;           // README/SHEM/LOG — не записываемые;  
                                             // LOG пишется только через fm_log_append  
  uint8_t* d = file_data_ptr(id);        
  if (!d) return;                                
  if (len > s_files[id].max_size) len = s_files[id].max_size;          
  memset(d, 0, s_files[id].clusters * FM_SECTOR_SIZE);      
  memcpy(d, data, len);          
  fm_dir_set_size(id, len);            
}          
  
// Отдельный путь для лога: append-only, без перезаписи каталожного размера    
// на каждый чих — размер обновляем, чтобы хост видел рост файла.    
void fm_log_append(const uint8_t* data, uint32_t len) {      
  if (flash_log_append(data, len)) {  
    uint32_t llen = flash_store_log_len();  
    if (llen > s_files[FM_LOG].max_size) llen = s_files[FM_LOG].max_size;  
    fm_dir_set_size(FM_LOG, llen);  
  }  
}      

uint32_t fm_file_max_size(FmFileId id) { return s_files[id].max_size; }  

// Read-only доступ к образу для диагностики (cmd_fmtest в serial_cmd.cpp)    
// Образа целиком больше нет — возвращаем метаданные FAT/каталога    
const uint8_t* fm_disk_image()    { return s_meta; }      
uint32_t       fm_disk_image_len(){ return sizeof(s_meta); }       

void fm_set_ready(void) {      
  s_ready = true;  
  usb_msc.setUnitReady(true);   // диск "вставлен" для USB-хоста      
}    

bool fm_is_ready(void) { return s_ready; }  

