#pragma once  
// ============================================================================  
// file_manager.h — виртуальный USB-диск FAT12 для RP2040_Climate_Beacon  
// Спецификация V2.3:  
//  - RAM-диск FAT12, зеркало во Flash через flash_store (FOBJ_CONFIG);  
//  - файлы: SET.TXT, TX.TXT, README.TXT, SHEM.GIF, DEVICES.TBL, LOG.TXT;  
//  - MSC callback только копирует сектора и ставит флаги — коммит из loop();  
//  - поколения конфигурации: применение после SYNCHRONIZE CACHE + покоя.  
// ============================================================================  
  
#include <Arduino.h>  
  
// ----------------------------------------------------------------------------  
// Геометрия диска — ЕДИНСТВЕННОЕ место определения (спецификация V2.3)  
// ----------------------------------------------------------------------------  
#define FM_SECTOR_SIZE     512  
#define FM_SECTOR_COUNT    256          // 128 КБ RAM-диск  
#define FM_DISK_SIZE       (FM_SECTOR_COUNT * FM_SECTOR_SIZE)  
  
// Раскладка секторов:  
//   0        — boot sector  
//   1        — FAT12  
//   2..4     — корневой каталог (48 записей по 32 байта)  
//   5..      — данные файлов, каждому фиксированное окно кластеров  
// Кластер = 1 сектор (512 Б). Первый кластер данных = 2 (FAT-нумерация).  
  
// ----------------------------------------------------------------------------  
// Дескриптор файла — таблица вместо разбросанных констант  
// ----------------------------------------------------------------------------  
struct FmFile {  
  char     name[12];        // "SET     TXT" в формате 8.3  
  uint16_t first_cluster;   // первый кластер в FAT  
  uint16_t clusters;        // резерв кластеров (окно на диске)  
  uint32_t max_size;        // макс. размер содержимого  
  bool     read_only;       // README.TXT, SHEM.GIF — восстанавливаются из прошивки  
};  
  
// Индексы файлов  
enum FmFileId : uint8_t {  
  FM_SET = 0,   // SET.TXT   — железные настройки  
  FM_TX,        // TX.TXT    — расписание передач  
  FM_README,    // README.TXT— инструкция (read-only)  
  FM_SHEM,      // SHEM.GIF  — схема подключения (read-only)  
  FM_DEVICES,   // DEVICES.TBL — таблица устройств  
  FM_LOG,       // LOG.TXT   — суточный климат-отчёт  
  FM_FILE_COUNT  
};  
  
// Битовая маска затронутых ПК регионов (pc_written_regions)  
#define FM_REGION_FAT      0x01   // бут/FAT/каталог  
#define FM_REGION_SET      0x02  
#define FM_REGION_TX       0x04  
#define FM_REGION_DEVICES  0x08  
#define FM_REGION_LOG      0x10  
#define FM_REGION_READONLY 0x20   // запись в README/SHEM → восстановить  
  
// ----------------------------------------------------------------------------  
// API  
// ----------------------------------------------------------------------------  
  
// Регистрация MSC-интерфейса в TinyUSB — вызывать ПЕРВЫМ делом в setup(),  
// до Serial.begin() и ожидания хоста (дескрипторы до энумерации).  
void fm_msc_register();  
  
// Инициализация: загрузка образа из Flash (flash_store_read FOBJ_CONFIG)  
// или генерация диска по умолчанию. Требует flash_store_init() до вызова.  
void fm_init();    
  
// Сервисный тик из loop(): дебаунс записи ПК (~800 мс покоя),  
// постановка flash_store_request(FREQ_CONFIG), инкремент поколения.  
void fm_update();  
  
// Образ диска для flash_store_commit()  
const uint8_t* fm_disk_image();  
uint32_t       fm_disk_image_len();  
  
// Доступ к содержимому файлов (для config_parser и climate)  
const uint8_t* fm_file_data(FmFileId id);   // указатель на данные в RAM-диске  
uint32_t       fm_file_size(FmFileId id);   // фактический размер из каталога  
void           fm_file_write(FmFileId id, const uint8_t* data, uint32_t len);  
  
// Флаги активности ПК  
extern volatile bool     pc_file_written;        // SET/TX изменены → стоп TX  
extern volatile uint8_t  pc_written_regions;     // битовая маска FM_REGION_*  
extern volatile uint32_t last_msc_write_time;    // millis() последней записи  

// Размер окна файла, байт  
uint32_t fm_file_max_size(FmFileId id);  

void fm_set_ready(void);                 // диск "вставлен" для хоста  
bool fm_is_ready(void);  

void fm_log_append(const uint8_t* data, uint32_t len);  
