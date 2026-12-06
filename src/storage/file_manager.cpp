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
//           SHEM=38..117 (80), DEVICES=118..121 (4), LOG=122..245 (124)    
// SET/TX: 8 кластеров, но max_size = 4076 — гарантия записи в слот Flash    
// (FS_DATA_MAX - 4 = 4076; файл больше молча не сохранился бы)    
static const FmFile s_files[FM_FILE_COUNT] = {      
  { "SET     TXT",   2,   8,   4076,    false },   // FM_SET      
  { "TX      TXT",  10,   8,   4076,    false },   // FM_TX      
  { "README  TXT",  18,  20,  20 * 512, true  },   // FM_README    
  { "SHEM    GIF",  38,  80,  80 * 512, true  },   // FM_SHEM    
  { "DEVICES TBL", 118,   4,   4 * 512, false },   // FM_DEVICES    
  { "LOG     TXT", 122, 124, 124 * 512, false },   // FM_LOG    
};    
  
// ----------------------------------------------------------------------------  
// Состояние  
// ----------------------------------------------------------------------------  
static uint8_t  ram_disk[FM_DISK_SIZE];           // 128 КБ RAM-диск  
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
    ram_disk[i]   = (ram_disk[i] & 0x0F) | ((val << 4) & 0xF0);  
    ram_disk[i+1] = val >> 4;  
  } else {  
    ram_disk[i]   = val & 0xFF;  
    ram_disk[i+1] = (ram_disk[i+1] & 0xF0) | ((val >> 8) & 0x0F);  
  }  
}  
  
// Сектор ↔ кластер: сектор = 5 + (cluster - 2)  
static uint32_t cluster_to_sector(uint16_t cl) { return 5 + (cl - 2); }  
  
// Регион файла по LBA → бит маски  
static uint8_t region_mask_for_lba(uint32_t lba) {  
  if (lba < 5) return FM_REGION_FAT;  
  for (uint8_t f = 0; f < FM_FILE_COUNT; f++) {  
    uint32_t first = cluster_to_sector(s_files[f].first_cluster);  
    uint32_t last  = first + s_files[f].clusters - 1;  
    if (lba >= first && lba <= last)  
      if (s_files[f].read_only) return FM_REGION_READONLY;  
       switch (f) {  
         case FM_SET:     return FM_REGION_SET;  
         case FM_TX:      return FM_REGION_TX;  
         case FM_DEVICES: return FM_REGION_DEVICES;  
         case FM_LOG:     return FM_REGION_LOG;  
         default:         return FM_REGION_READONLY;  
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
  memset(ram_disk, 0, sizeof(ram_disk));  
  
  // --- Сектор 0: boot ---  
  ram_disk[0] = 0xEB; ram_disk[1] = 0x3C; ram_disk[2] = 0x90;  
  memcpy(&ram_disk[3], "MSDOS5.0", 8);  
  ram_disk[11] = FM_SECTOR_SIZE & 0xFF; ram_disk[12] = FM_SECTOR_SIZE >> 8;  
  ram_disk[13] = 1;                       // секторов на кластер  
  ram_disk[14] = 1; ram_disk[15] = 0;     // резервных секторов  
  ram_disk[16] = 1;                       // число FAT  
  ram_disk[17] = 48; ram_disk[18] = 0;    // записей каталога  
  ram_disk[19] = FM_SECTOR_COUNT & 0xFF; ram_disk[20] = FM_SECTOR_COUNT >> 8;  
  ram_disk[21] = 0xF8;                    // media descriptor  
  ram_disk[22] = 1; ram_disk[23] = 0;     // секторов на FAT  
  ram_disk[510] = 0x55; ram_disk[511] = 0xAA;  
  
  // --- Сектор 1: FAT12 ---  
  uint32_t fat = FM_SECTOR_SIZE;  
  ram_disk[fat+0] = 0xF8; ram_disk[fat+1] = 0xFF; ram_disk[fat+2] = 0xFF;  
  for (uint8_t f = 0; f < FM_FILE_COUNT; f++) {  
    for (uint16_t c = s_files[f].first_cluster;  
         c < s_files[f].first_cluster + s_files[f].clusters - 1; c++)  
      set_fat12_entry(fat, c, c + 1);  
    set_fat12_entry(fat, s_files[f].first_cluster + s_files[f].clusters - 1, 0xFFF);  
  }  
  
  // --- Сектора 2..4: каталог ---  
  uint8_t* dir = &ram_disk[2 * FM_SECTOR_SIZE];  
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
  
static void fm_write_defaults() {  
  uint8_t* d; uint32_t len = 0;  
  
  d = &ram_disk[cluster_to_sector(s_files[FM_SET].first_cluster) * FM_SECTOR_SIZE];  
  fm_default_set_txt(d, &len);  fm_dir_set_size(FM_SET, len);  
  
  d = &ram_disk[cluster_to_sector(s_files[FM_TX].first_cluster) * FM_SECTOR_SIZE];  
  fm_default_tx_txt(d, &len);   fm_dir_set_size(FM_TX, len);  
  
  d = &ram_disk[cluster_to_sector(s_files[FM_README].first_cluster) * FM_SECTOR_SIZE];  
  fm_default_readme_txt(d, &len); fm_dir_set_size(FM_README, len);  
  
  d = &ram_disk[cluster_to_sector(s_files[FM_SHEM].first_cluster) * FM_SECTOR_SIZE];  
  memcpy(d, shem_gif, shem_gif_len); fm_dir_set_size(FM_SHEM, shem_gif_len);  
  
  d = &ram_disk[cluster_to_sector(s_files[FM_DEVICES].first_cluster) * FM_SECTOR_SIZE];    
  fm_default_devices(d, &len); fm_dir_set_size(FM_DEVICES, len);    
    
  d = &ram_disk[cluster_to_sector(s_files[FM_LOG].first_cluster) * FM_SECTOR_SIZE];    
  fm_default_log(d, &len); fm_dir_set_size(FM_LOG, len);    
}    
  
// Обновить размер файла в записи каталога  
static void fm_dir_set_size(FmFileId id, uint32_t size) {  
  uint8_t* e = &ram_disk[2 * FM_SECTOR_SIZE + id * 32];  
  e[28] = size & 0xFF; e[29] = (size >> 8) & 0xFF;  
  e[30] = (size >> 16) & 0xFF; e[31] = (size >> 24) & 0xFF;  
}  
  
// ----------------------------------------------------------------------------  
// MSC callbacks — ТОЛЬКО копия в RAM + флаги. Никакого Flash здесь.  
// ----------------------------------------------------------------------------  
static int32_t msc_read_cb(uint32_t lba, void* buf, uint32_t bufsize) {  
  if (lba >= FM_SECTOR_COUNT) return -1;  
  memcpy(buf, &ram_disk[lba * FM_SECTOR_SIZE], bufsize);  
  return bufsize;  
}  
  
static int32_t msc_write_cb(uint32_t lba, uint8_t* buf, uint32_t bufsize) {  
  if (lba >= FM_SECTOR_COUNT) return -1;  
  memcpy(&ram_disk[lba * FM_SECTOR_SIZE], buf, bufsize);  
  last_msc_write_time = millis();  
  rt.usb_connected = true;  
  
  uint32_t last_lba = lba + bufsize / FM_SECTOR_SIZE - 1;  
  for (uint32_t s = lba; s <= last_lba; s++)  
    pc_written_regions |= region_mask_for_lba(s);  
  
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
    
  fm_set_ready();   // s_ready = true + setUnitReady — одна точка      
}      
  
void fm_update() {  
  // Дебаунс: ПК писал и наступил покой → коммит конфигурации  
  if (pc_written_regions == 0) return;  
  if (millis() - last_msc_write_time < FM_PC_QUIET_MS) return;  
  
  // Восстановление read-only файлов из прошивки  
  if (pc_written_regions & FM_REGION_READONLY) {  
    uint8_t* d = &ram_disk[cluster_to_sector(s_files[FM_README].first_cluster) * FM_SECTOR_SIZE];  
    uint32_t len; fm_default_readme_txt(d, &len); fm_dir_set_size(FM_README, len);  
    d = &ram_disk[cluster_to_sector(s_files[FM_SHEM].first_cluster) * FM_SECTOR_SIZE];  
    memcpy(d, shem_gif, shem_gif_len); fm_dir_set_size(FM_SHEM, shem_gif_len);  
  }  
  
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
  return &ram_disk[cluster_to_sector(s_files[id].first_cluster) * FM_SECTOR_SIZE];  
}  
  
uint32_t fm_file_size(FmFileId id) {  
  const uint8_t* e = &ram_disk[2 * FM_SECTOR_SIZE + id * 32];  
  return e[28] | (e[29] << 8) | ((uint32_t)e[30] << 16) | ((uint32_t)e[31] << 24);  
}  
  
void fm_file_write(FmFileId id, const uint8_t* data, uint32_t len) {    
  if (len > s_files[id].max_size) len = s_files[id].max_size;    
  uint8_t* d = &ram_disk[cluster_to_sector(s_files[id].first_cluster) * FM_SECTOR_SIZE];    
  memset(d, 0, s_files[id].clusters * FM_SECTOR_SIZE);  // чистый хвост за данными    
  memcpy(d, data, len);    
  fm_dir_set_size(id, len);    
}    

uint32_t fm_file_max_size(FmFileId id) { return s_files[id].max_size; }  

// Read-only доступ к образу для диагностики (cmd_fmtest в serial_cmd.cpp)    
const uint8_t* fm_disk_image()    { return ram_disk; }    
uint32_t       fm_disk_image_len(){ return FM_DISK_SIZE; }    

void fm_set_ready(void) {      
  s_ready = true;  
  usb_msc.setUnitReady(true);   // диск "вставлен" для USB-хоста      
}    

bool fm_is_ready(void) { return s_ready; }  

