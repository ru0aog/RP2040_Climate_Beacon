#pragma once
// ============================================================================
// src/storage/flash_store.h — транзакционное хранилище во Flash RP2040 (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Спецификация:
//  - Отказоустойчивое хранение объектов конфигурации, таблицы устройств и
//    аппаратного паспорта по кольцевым слотам с монотонным номером поколения,
//    контрольной суммой CRC32 и маркером валидности в конце сектора;
//  - Строгое выполнение операций стирания и программирования из RAM с
//    синхронной парковкой второго ядра, запретом прерываний и сбросом кэша XIP;
//  - Автодетект реального объёма микросхемы Flash по заворачиванию адресов XIP,
//    защита области кода прошивки и управление секторами слотов изображений.
//
// Зависимости:
//   - Файлы: src/diagnostics.h, src/watchdog.h, src/trx/core_sync.h,
//            src/storage/file_manager.h (<hardware/flash.h>, <pico/flash.h>)
//   - Аппаратура/шины: внешняя QSPI Flash микроконтроллера RP2040
//
// Порядок использования (API):
//   1. flash_store_init() — определение объёма Flash и поиск актуальных слотов
//      при старте в setup();
//   2. flash_store_read() — чтение последнего валидного поколения объекта;
//   3. flash_store_request() / flash_store_commit() — постановка отложенного
//      запроса на запись и его безопасное выполнение из главного цикла;
//   4. flash_pic_*() — проверка, стирание и посекторная запись слотов картинок.
// ============================================================================

#include <Arduino.h>    
#include <hardware/flash.h>   // PICO_FLASH_SIZE_BYTES, FLASH_SECTOR_SIZE, FLASH_PAGE_SIZE    

// ----------------------------------------------------------------------------  
// Типы хранимых объектов (каждый — свой набор слотов)  
// ----------------------------------------------------------------------------  
enum FlashObjType : uint8_t {      
  FOBJ_SET = 0,       // содержимое SET.TXT      
  FOBJ_TX,            // содержимое TX.TXT      
  FOBJ_DEVICES,       // DEVICES.TBL      
  FOBJ_HWPASSPORT,      
  FOBJ_COUNT          // 4 объекта — LOG.TXT живёт в отдельном окне, не в слотах    
};      
  
// ----------------------------------------------------------------------------  
// Аппаратный паспорт устройства (FOBJ_HWPASSPORT)  
// ----------------------------------------------------------------------------  
struct HwPassport {  
  uint32_t clk_sys_max_hz;    // доказанный потолок разгона (−3% от найденного)  
  uint32_t pll_vco_max_hz;    // максимум VCO из OCTEST  
  int32_t  xosc_corr_ppb;     // коррекция кварца, ppb (знаковая)  
  uint32_t watchdog_resets;   // накопленный счётчик сбросов по watchdog  
  uint32_t boot_count;        // счётчик загрузок  
  uint32_t rtc_epoch_saved;   // последний сохранённый epoch внутреннего RTC    
                              // (0 = не сохранялся; для RTC_INTERNAL)
};  
  
// ----------------------------------------------------------------------------  
// Очередь запросов на Flash-операции  
// MSC callback только ставит запрос; коммит — из loop() в состоянии  
// CONFIG_UPDATE / LOG_FLUSH через flash_store_commit().  
// ----------------------------------------------------------------------------  
enum FlashReq : uint8_t {      
  FREQ_NONE = 0,      
  FREQ_CONFIG,        // записать SET.TXT + TX.TXT (новое поколение каждого)        
  FREQ_PASSPORT,      // записать аппаратный паспорт      
  FREQ_DEVICES        // записать таблицу устройств    
  // FREQ_LOG удалён: лог пишется через log_ring_append() —    
  // кольцевое окно, без очереди и слотов    
};      
  
// ----------------------------------------------------------------------------  
// API  
// ----------------------------------------------------------------------------  
  
// Инициализация: скан слотов, выбор новейших валидных поколений.  
// Вызывать из setup() до file_manager.  
void flash_store_init();  
  
// Поставить запрос в очередь (из MSC callback / подсистем). Быстро, без Flash.  
void flash_store_request(FlashReq req);  
  
// Есть ли необработанные запросы.  
bool flash_store_pending();  
  
// Выполнить все накопленные запросы. ВЫЗЫВАТЬ ТОЛЬКО из loop()  
// в состояниях CONFIG_UPDATE/LOG_FLUSH, когда:  
//   - DDS остановлен, Core 1 припаркован (CORE1_PARKED);  
//   - ВЧ выключен;  
//   - USB-стек уведомлён (между MSC-командами).  
// Внутри: FLASH-SAFE EXECUTE — erase/program из SRAM.  
// Возвращает true при успехе всех операций.  
bool flash_store_commit();  

// FS_LOG_MAGIC удалён: кольцевой лог не использует заголовок окна —    
// валидность каждой записи определяется её собственным CRC32.

// Чтение последних валидных данных объекта в buf.  
// Возвращает длину или 0, если валидных слотов нет.  
uint32_t flash_store_read(FlashObjType t, uint8_t* buf, uint32_t buf_size);  
  
// Запись объекта (данные уже в RAM). НЕ вызывать напрямую из IRQ —  
// только через flash_store_request() + flash_store_commit(),  
// либо из контекста, где Flash-safe execute уже обеспечен.  
bool flash_store_write(FlashObjType t, const uint8_t* data, uint32_t len);  
  
// Доступ к аппаратному паспорту (кэш в RAM, обновляется при commit).  
const HwPassport* flash_store_passport();  
void flash_store_update_passport(const HwPassport* p); // ставит FREQ_PASSPORT  

// Лог-окно (FS_LOG_FLASH_OFF, 512 КБ) обслуживает log_ring —    
// кольцевой бинарный лог. Прямой доступ отсюда удалён:    
// чтение/запись только через log_ring.h API.    

// ----------------------------------------------------------------------------    
// Геометрия Flash    
// ----------------------------------------------------------------------------    
#define FS_SECTOR_SIZE     4096u          // сектор стирания RP2040    
#define FS_SLOTS           8u             // слотов на каждый тип объекта    
#define FS_STORE_BYTES     (FOBJ_COUNT * FS_SLOTS * FS_SECTOR_SIZE)   // 4×8×4КБ = 128 КБ    
  
#define FS_LOG_FLASH_LEN   (64u * 1024u)                            // 64 КБ (16 секторов = 2048 записей)
#define FS_RPT_FLASH_LEN   (64u * 1024u)                            // 64 КБ (16 секторов = 16 отчётов)

// Карта в пределах 2 МБ Flash: 1 универсальный слот PIC_00.BMP (320x256 Стандарт или 640x496 HD)
#define FS_PIC_MAX_SLOTS   1u
#define FS_PIC_MAX_W       640u
#define FS_PIC_MAX_H       496u
#define FS_PIC_MAX_BMP     (54u + FS_PIC_MAX_W * FS_PIC_MAX_H * 3u) // 952374 Б
#define FS_PIC_SECTORS     234u                                     // 234 * 4096 = 958464 Б (936 КБ)
#define FS_PIC_SLOT_LEN    (FS_PIC_SECTORS * FS_SECTOR_SIZE)
#define FS_PIC_DEF_BMP_SZ  245814u                                  // 54 + 320*256*3 (встроенные заставки)

uint32_t       flash_detected_bytes(void);
uint32_t       flash_store_region_off(void);
uint32_t       flash_log_region_off(void);
uint32_t       flash_rpt_region_off(void);
uint8_t        flash_pic_slot_count(void);
uint32_t       flash_pic_region_off(void);
#define FS_LOG_FLASH_OFF   (flash_log_region_off())
#define FS_RPT_FLASH_OFF   (flash_rpt_region_off())

const uint8_t* flash_pic_xip_ptr(uint8_t slot);
bool           flash_pic_get_info(uint8_t slot, uint16_t* out_w, uint16_t* out_h, uint32_t* out_file_sz);
bool           flash_pic_is_valid(uint8_t slot);
bool           flash_pic_erase_sectors(uint8_t slot, uint16_t sec_count);
bool           flash_pic_program_sector(uint8_t slot, uint16_t sec_idx, const uint8_t* data4k);
bool           flash_pic_write_sector(uint8_t slot, uint16_t sec_idx, const uint8_t* data4k);


