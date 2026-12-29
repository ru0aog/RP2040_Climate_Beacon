#pragma once
// ============================================================================
// src/storage/file_manager.h — виртуальный USB-диск FAT16 и TinyUSB MSC (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Спецификация:
//  - Виртуальный накопитель FAT16 объёмом 10 МБ с минимальным расходом RAM:
//    загрузочный сектор, таблица FAT и корневой каталог синтезируются на лету,
//    большие файлы отдаются напрямую из Flash/rodata или строятся потоково;
//  - Поддержка редактирования конфигурационных файлов с ПК (включая сценарии
//    атомарного сохранения через временный файл в свободном пуле кластеров)
//    с дебаунсом записи, прерыванием активной TX и запросом коммита во Flash;
//  - Двухбуферный конвейер приёма пользовательских изображений BMP с управлением
//    потоком USB без блокировки обработчика прерываний MSC.
//
// Зависимости:
//   - Файлы: src/storage/flash_store.h, src/storage/log_ring.h,
//            src/storage/config_parser.h, src/storage/shem_gif.h,
//            src/diagnostics.h, src/beacon_state.h, src/modes/sstv_pics.h,
//            src/ui/gui_cmd.h (<Adafruit_TinyUSB.h>)
//   - Аппаратура/шины: аппаратный контроллер USB Device RP2040
//
// Порядок использования (API):
//   1. fm_msc_register() — регистрация дескрипторов MSC до старта USB-стека;
//   2. fm_init() — построение геометрии диска и загрузка файлов из Flash;
//   3. fm_update() — обслуживание дебаунса записи файлов и конвейера картинок
//      в главном цикле loop();
//   4. fm_file_data() / fm_file_size() / fm_file_write() — чтение и обновление
//      буферов файлов из подсистем прошивки.
// ============================================================================

#include <Arduino.h>    
    
// ----------------------------------------------------------------------------    
// Геометрия диска — ЕДИНСТВЕННОЕ место определения    
// ----------------------------------------------------------------------------    
#define FM_SECTOR_SIZE     512    
#define FM_SECTOR_COUNT    20480        // 10 МБ виртуальный диск    
#define FM_DISK_SIZE       (FM_SECTOR_COUNT * FM_SECTOR_SIZE)    
    
// Раскладка секторов (FAT16, кластер = 1 сектор):    
//   0        — boot sector (BPB: FAT16, 1 FAT, 512 записей каталога)    
//   1..80    — FAT16 (80 секторов, 20480 записей по 2 Б ≥ 20398 кластеров)    
//   81       — корневой каталог (1 сектор, 16 записей по 32 байта)    
//   82..     — данные файлов, каждому фиксированное окно кластеров    
#define FM_FAT_SECTORS     80    
#define FM_ROOT_SECTORS    1    
#define FM_DATA_START_LBA  (1 + FM_FAT_SECTORS + FM_ROOT_SECTORS)  // 82    
  
// ----------------------------------------------------------------------------  
// Дескриптор файла — таблица вместо разбросанных констант  
// ----------------------------------------------------------------------------  
struct FmFile {    
  char     name83[12];      // "SET     TXT" в формате 8.3    
  uint16_t first_cluster;   // первый кластер в FAT (нумерация с 2)    
  uint16_t clusters;        // резерв кластеров (окно на диске)    
  uint32_t lba;             // первый LBA окна файла    
  uint32_t max_size;        // макс. размер содержимого    
  bool     read_only;       // README/SHEM/LOG — запись проглатывается    
};    
  
// Индексы файлов — порядок = порядок записей в корневом каталоге    
// и порядок окон кластеров на диске (s_files в file_manager.cpp).    
enum FmFileId : uint8_t {    
  FM_SET = 0,   // SET.TXT   — железные настройки    
  FM_TX,        // TX.TXT    — расписание передач    
  FM_README,    // README.TXT— инструкция (read-only)    
  FM_SHEM,      // SHEM.GIF  — схема подключения (read-only, ≤128 КБ)    
  FM_DEVICES,   // DEVICES.TBL — таблица устройств    
  FM_LOG,       // LOG.TXT   — климат-лог, окно до 1.5 МБ (данные во Flash)
  FM_PIC0,      // PIC_00.BMP — пользовательская картинка SSTV (320x256 или 640x496 Flash)
  FM_PIC1,      // PIC_01.BMP — штатная заставка #1 (Вышка, read-only)
  FM_PIC2,      // PIC_02.BMP — штатная заставка #2 (Спутник, read-only)
  FM_PIC3,      // PIC_03.BMP — штатная заставка #3 (Яги, read-only)
  FM_COUNT      
};
  
// Битовая маска затронутых ПК регионов (pc_written_regions)  
#define FM_REGION_FAT      0x40            // бут/FAT/каталог (бит вне диапазона файлов)  
#define FM_REGION_SET      (1u << FM_SET)      // 0x01  
#define FM_REGION_TX       (1u << FM_TX)       // 0x02  
#define FM_REGION_DEVICES  (1u << FM_DEVICES)  // 0x10  
#define FM_REGION_LOG      (1u << FM_LOG)      // 0x20  
#define FM_REGION_READONLY 0x80            // запись в README/SHEM → восстановить  
  
// ----------------------------------------------------------------------------  
// API  
// ----------------------------------------------------------------------------  
  
// Регистрация MSC-интерфейса в TinyUSB — вызывать ПЕРВЫМ делом в setup(),  
// до Serial.begin() и ожидания хоста (дескрипторы до энумерации).  
void fm_msc_register();  
  
// Инициализация: загрузка SET/TX/DEVICES из Flash (FOBJ_SET/FOBJ_TX/    
// FOBJ_DEVICES), генерация дефолтов при отсутствии, размер LOG из    
// flash_store_log_len(). Требует flash_store_init() до вызова.    
void fm_init();      
    
// Сервисный тик из loop(): дебаунс записи ПК (~800 мс покоя),    
// постановка flash_store_request(FREQ_CONFIG), инкремент поколения.    
void fm_update();    
    
// Метаданные диска для диагностики (cmd_fmtest): boot-сектор.    
// Образа целиком нет — FAT/каталог синтезируются в msc_read_cb.    
const uint8_t* fm_disk_image();    
uint32_t       fm_disk_image_len();    
    
// Доступ к содержимому файлов (для config_parser и climate).    
// FM_LOG → XIP-указатель на окно Flash (read-only, не memcpy-писать!).    
// FM_README/FM_SHEM → NULL (синтез в msc_read_cb).    
const uint8_t* fm_file_data(FmFileId id);      
uint32_t       fm_file_size(FmFileId id);   // фактический размер из каталога    
void           fm_file_write(FmFileId id, const uint8_t* data, uint32_t len);    
const FmFile*  fm_file_table();             // s_files[FM_COUNT] — для FMTABLE/commit    
  
// Флаги активности ПК  
extern volatile bool     pc_file_written;        // SET/TX изменены → стоп TX  
extern volatile uint8_t  pc_written_regions;     // битовая маска FM_REGION_*  
extern volatile uint32_t last_msc_write_time;    // millis() последней записи  

// Размер окна файла, байт  
uint32_t fm_file_max_size(FmFileId id);  

void fm_set_ready(void);                 // диск "вставлен" для хоста  
bool fm_is_ready(void);  
void fm_request_reenum(void);            // ручной re-enum (команда REENUM):    
                                         // detach/attach в fm_update(),    
                                         // COM-порт упадёт на ~1 с

bool fm_save_inflight(void);   // запись хоста принята, дебаунс/парсер ещё идёт

bool fm_pic_busy(void);

void fm_refresh_pic_sizes(void);
void fm_pic_read_builtin(uint8_t builtin_idx, uint32_t off, uint8_t* dst, uint32_t len);
void fm_refresh_reports(void);           // обновить слоты суточных отчётов MM-DD_AA.TXT в каталоге

