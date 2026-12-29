#pragma once
// ============================================================================
// src/board_init.h — самодиагностика и автоконфигурация I2C-шин (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Спецификация:
//  - три режима: BASIC (каждый старт, пинг по DEVICES.TBL),
//    DDS_CAL (заглушка: OCTEST отключён, разгон задаётся статически в vfo_dds),
//    EXTREME (заглушка: только ручная Serial-команда);
//  - OCTEST НЕ привязан к отсутствию DEVICES.TBL;
//  - I2C-скан всех аппаратных пар SDA/SCL с восстановлением шины (bus-recovery),
//    фильтрацией плавающих линий и исключением пинов из SCAN_EXCLUDE;
//  - верификация чипов по ответу регистров и сохранение карты в DEVICES.TBL;
//  - трёхуровневая модель: DEVICES.TBL -> стартовый пинг -> runtime-статус.
//
// Зависимости (для экспорта в сторонние проекты):
//   - Файлы: src/diagnostics.h, src/beacon_state.h, src/watchdog.h,
//            src/storage/config_parser.h, src/storage/file_manager.h,
//            src/storage/flash_store.h, src/vfo/vfo_dds.h (<Wire.h>)
//   - Аппаратура/шины: аппаратные контроллеры I2C0 (Wire) и I2C1 (Wire1) RP2040
//
// Порядок использования (API):
//   1. board_first_start_pending() — проверка наличия валидной DEVICES.TBL;
//   2. board_init(mode) — запуск полного скана при первом старте или пинга
//      сохранённых устройств при штатной загрузке;
//   3. board_ping_device(dev) / i2c_bus_recovery(sda, scl) — точечная проверка
//      и восстановление шины из драйверов периферии;
//   4. board_devices_table() / board_devices_table_len() — доступ к таблице
//      устройств для записи во Flash.
// ============================================================================

#include <Arduino.h>  
#include <Wire.h>  
  
// ----------------------------------------------------------------------------  
// Таблица устройств — дескрипторы по 5 байт (как в V1)  
//   [0] = найден (1/0)  
//   [1] = шина (0=Wire, 1=Wire1)  
//   [2] = пин SDA  
//   [3] = пин SCL  
//   [4] = I2C-адрес  
// ----------------------------------------------------------------------------  
extern uint8_t device_SI[5];   // Si5351   (0x60)  
extern uint8_t device_DS[5];   // DS3231/DS1307 (0x68)  
extern uint8_t device_BM[5];   // BME280/BMP280/BMP180 (0x76/0x77)  
extern uint8_t device_AH[5];   // AHT20    (0x38)  
extern uint8_t device_AT[5];   // AT24Cxx  (0x50..0x57)  
extern uint8_t device_DL[5];   // резерв  
  
// ----------------------------------------------------------------------------  
// Режимы инициализации  
// ----------------------------------------------------------------------------  
enum BoardInitMode : uint8_t {  
  BI_BASIC = 0,   // каждый старт: загрузка DEVICES.TBL + точечный пинг  
  BI_FULL_SCAN,   // полный I2C-скан + запись DEVICES.TBL (первый старт/USR)  
  BI_DDS_CAL,     // basic_verify + заглушка OCTEST (разгон статичный в vfo_dds)    
  BI_EXTREME      // заглушка OCTEST (только Serial-команда)    
};  
  
// ----------------------------------------------------------------------------  
// API  
// ----------------------------------------------------------------------------  
  
// Главная точка входа из setup(). mode выбирается по условиям:  
//   DEVICES.TBL пустая/битая ИЛИ кнопка USR при старте → BI_FULL_SCAN;  
//   паспорт разгона отсутствует → дополнительно BI_DDS_CAL;  
//   иначе → BI_BASIC.  
void board_init(BoardInitMode mode);  
  
// Проверка «первого старта»: DEVICES.TBL пустая или кнопка USR удержана.  
bool board_first_start_pending();  
  
// Точечная проверка устройства по дескриптору (без полного скана).  
// Возвращает true, если чип отвечает на сохранённых пинах/адресе.  
bool board_ping_device(const uint8_t dev[5]);  
  
// Полный I2C-скан всех разрешённых пар SDA/SCL с bus-recovery.  
// Результат — в device_* и DEVICES.TBL.  
void board_full_scan();  
  
// Заглушка: OCTEST отключён. Разгон pll_sys задаётся статически в vfo_dds    
// (DDS_SYS_HZ=192 МГц). Паспортные clk_sys_max/pll_vco_max — исторические.    
void board_run_dds_cal(bool extreme);    
  
// Доступ к таблице для flash_store (FOBJ_DEVICES).  
const uint8_t* board_devices_table();  
uint32_t       board_devices_table_len();  

// 9 тактов SCL при зависшей SDA — вызывать до Wire.begin() после мягкого ребута  
void i2c_bus_recovery(uint8_t sda, uint8_t scl);  
