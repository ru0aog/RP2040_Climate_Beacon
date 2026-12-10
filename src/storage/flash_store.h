#pragma once  
// ============================================================================  
// flash_store.h — транзакционное хранилище данных во Flash RP2040  
// Спецификация V2.3:  
//  - слоты с поколениями (seq), выбор новейшего валидного;  
//  - порядок записи: данные → CRC → метаданные → valid flag ПОСЛЕДНИМ;  
//  - тяжёлые erase/program НЕ в MSC callback — только через очередь из loop();  
//  - протокол FLASH-SAFE EXECUTE: весь код/данные операции в SRAM.  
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
  
// Окно отчётов: 256 КБ в свободной области после прошивки (лог не трогаем)  
#define FS_RPT_FLASH_OFF   0x100000u                          // 1 МБ — с запасом под рост firmware  
#define FS_RPT_FLASH_LEN   (256u * 1024u)                     // 0x100000..0x13FFFF  
  
// Окно лога: без изменений  
#define FS_LOG_FLASH_LEN   (512u * 1024u)  
#define FS_LOG_FLASH_OFF   (PICO_FLASH_SIZE_BYTES - FS_STORE_BYTES - FS_LOG_FLASH_LEN)  

// FS_LOG_MAGIC удалён: кольцевой лог не использует заголовок окна —    
// валидность каждой записи определяется её собственным CRC32.    