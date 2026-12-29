#pragma once
// ============================================================================
// src/beacon_state.h — конечный автомат и runtime-состояние маяка (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Спецификация:
//  - Централизованная структура состояния подсистем (RTC, USB, VFO, датчики,
//    флаги передачи и поколений конфигурации) взамен разрозненных глобалов;
//  - Конечный автомат режимов работы с управлением сторожевым таймером;
//  - Безопасная обработка асинхронных запросов остановки TX и сбоев через
//    отложенные флаги в начале главного цикла;
//  - Арбитраж владения передатчиком и блокировка фонового I2C-трафика
//    на время подготовки и ведения передачи.
//
// Зависимости (для экспорта в сторонние проекты):
//   - Файлы: src/diagnostics.h, src/watchdog.h, src/vfo/vfo.h, src/ui/gui_status.h
//   - Аппаратура/шины: нет
//
// Порядок использования (API):
//   1. beacon_init() — сброс состояния и запуск автомата в setup();
//   2. beacon_process_requests() — обработка отложенных запросов в начале loop();
//   3. beacon_set_state() — перевод автомата между состояниями;
//   4. beacon_request_tx_stop() / beacon_request_error() — запрос прерывания.
// ============================================================================

#include <Arduino.h>  
  
// ----------------------------------------------------------------------------  
// Состояния конечного автомата  
// ----------------------------------------------------------------------------  
enum BeaconState : uint8_t {  
  ST_INIT = 0,        // инициализация подсистем (setup)  
  ST_SELF_TEST,       // стартовая самодиагностика (эталоны JTTY, пинг устройств)  
  ST_IDLE,            // ожидание событий (расписание, замер, лог)  
  ST_MEASURE,         // опрос метеодатчиков  
  ST_LOG_FLUSH,       // суточная запись климат-буфера в LOG.TXT  
  ST_CONFIG_UPDATE,   // применение новой конфигурации с USB-диска  
  ST_TX_PREPARE,      // подготовка к передаче: VFO, сетка, усилитель  
  ST_TX_ACTIVE,       // передача JTTY-кадров  
  ST_TX_STOP,         // штатная/аварийная остановка ВЧ-тракта  
  ST_SLEEP,           // энергосбережение (WFI)  
  ST_ERROR_RECOVERY,  // классифицированное восстановление после ошибки  
  ST_COUNT  
};  
  
// ----------------------------------------------------------------------------  
// Причины остановки передачи (arg для EV_TX_ABORT / журнала)  
// ----------------------------------------------------------------------------  
enum TxStopReason : uint8_t {  
  TX_STOP_OK = 0,       // штатное завершение всех кадров  
  TX_STOP_CONFIG,       // правка SET.TXT/TX.TXT с ПК во время передачи  
  TX_STOP_VFO_ERROR,    // set_tone() вернул false / генератор потерян  
  TX_STOP_I2C_ERROR,    // ошибка шины I2C  
  TX_STOP_SCHED_END,    // окно расписания закончилось  
  TX_STOP_CMD           // команда оператора (Serial)  
};  
  
// ----------------------------------------------------------------------------  
// Владелец передатчика.  
// NONE = тракт свободен; SCHED = задача расписания/ручная *TX-команда.  
// ----------------------------------------------------------------------------  
enum TxOwner : uint8_t {  
  TX_OWNER_NONE = 0,  
  TX_OWNER_SCHED  
};
  
// ----------------------------------------------------------------------------  
// Причины перехода в ERROR_RECOVERY  
// ----------------------------------------------------------------------------  
enum ErrorSource : uint8_t {  
  ERR_NONE = 0,  
  ERR_I2C_HANG,         // зависание шины I2C → bus recovery  
  ERR_VFO_LOST,         // потеря активного генератора  
  ERR_RTC_LOST,         // потеря RTC → TIME_INVALID  
  ERR_FLASH,            // сбой Flash-транзакции  
  ERR_WATCHDOG          // восстановление после сброса по watchdog  
};  
  
// ----------------------------------------------------------------------------  
// Централизованное runtime-состояние устройства  
// (заменяет разрозненные глобальные флаги V1)  
// ----------------------------------------------------------------------------  
struct BeaconRuntime {  
  // Подсистемы  
  bool     rtc_responding;          // RTC отвечает по I2C  
  bool     rtc_oscillator_status_ok;// CH==0 (DS1307) / OSF==0 (DS3231)  
  bool     rtc_time_valid;          // время достоверно → расписание активно  
  bool     usb_connected;           // USB-хост подключён (MSC активен)  
  bool     vfo_ready;               // активный бэкенд генератора готов  
  bool     sensors_ready;           // хотя бы один метеодатчик найден  
  uint8_t  active_backend;          // VfoBackendId: 0=NONE 1=DDS 2=SI5351  
  
  // Передача  
  bool     is_transmitting;         // идёт излучение (блокирует сон и замеры)  
  int8_t   current_task;            // индекс активной задачи TaskItem, -1 = нет  
  uint8_t  tx_owner;                // TxOwner — кто держит тракт  
  
  // Конфигурация  
  bool     config_pending;          // ПК изменил SET/TX — применить в CONFIG_UPDATE  
  uint32_t config_generation;       // поколение записанной ПК конфигурации  
  uint32_t applied_generation;      // поколение применённой конфигурации  
  
  // Служебное  
  BeaconState state;                // текущее состояние автомата  
  uint32_t    state_entered_ms;     // millis() входа в состояние  
  uint8_t     last_tx_stop_reason;  // TxStopReason последней остановки  
  uint8_t     last_error_source;    // ErrorSource последнего ERROR_RECOVERY  
};  
  
// ----------------------------------------------------------------------------
// Системный режим работы (МАЯК / АПРС)
// ----------------------------------------------------------------------------
enum SysOpMode : uint8_t {
  SYS_MODE_BEACON = 0,  // автоматический маяк по расписанию TX.TXT
  SYS_MODE_APRS   = 1   // цифровой пакетный TNC-модем (KISS + UI-пакеты)
};

SysOpMode sysmode_get(void);
void      sysmode_set(SysOpMode m);
inline bool sysmode_aprs_mode(void) { return sysmode_get() == SYS_MODE_APRS; }

extern BeaconRuntime rt;            // единственный экземпляр (beacon_state.cpp)  
  
// ----------------------------------------------------------------------------  
// API автомата  
// ----------------------------------------------------------------------------  
  
// Инициализация: rt в нули, состояние ST_INIT.  
void beacon_state_init();  
  
// Перевод автомата в новое состояние.  
// Пишет EV_STATE_CHANGE в диагностику, обновляет state_entered_ms.  
void beacon_set_state(BeaconState s);  
  
// Время нахождения в текущем состоянии, мс (wrap-safe).  
uint32_t beacon_state_elapsed_ms();  
  
// Запрос аварийной остановки передачи (из любого места: MSC-callback,  
// Serial-команда, ошибка VFO). Автомат выполнит TX_STOP на ближайшем тике.  
void beacon_request_tx_stop(uint8_t reason);   // TxStopReason  
  
// Запрос перехода в ERROR_RECOVERY с указанием источника.  
void beacon_request_error(uint8_t source);     // ErrorSource  
  
// Арбитраж передатчика. acquire: false, если тракт занят другим владельцем.  
// release: снимает владение (is_transmitting гасит сам st_tx_stop/keyer).  
bool    beacon_tx_acquire(uint8_t owner);   // TxOwner  
void    beacon_tx_release(uint8_t owner);   // только свой owner снимает  
uint8_t beacon_tx_owner(void);              // TxOwner текущего владельца  
  
// Имя состояния для Serial/диагностики.  
const char* beacon_state_name(BeaconState s);  
  
// ----------------------------------------------------------------------------  
// Производные условия (читаются автоматом и power.cpp)  
// ----------------------------------------------------------------------------  
inline bool beacon_time_valid()     { return rt.rtc_time_valid; }  
inline bool beacon_can_transmit()   { return rt.rtc_time_valid && rt.vfo_ready  
                                           && rt.active_backend != 0; }  
inline bool beacon_can_sleep()      { return !rt.is_transmitting  
                                           && !rt.usb_connected  
                                           && !rt.config_pending; }  

void beacon_init(void);                  // инициализация автомата  
void beacon_process_requests(void);      // отложенные стоп/ошибки из loop()  

// Wire1 занята Si5351 на время TX_PREPARE + TX_ACTIVE — чужой I2C молчит.  
// Поднимается/снимается автоматом в beacon_set_state(), внешнего сеттера нет.  
bool beacon_i2c_busy(void);

