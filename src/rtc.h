#pragma once
// ============================================================================
// src/rtc.h — драйвер RTC (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Спецификация:
//  - DS3231 основной, DS1307 совместимый, внутренний RTC RP2040 — резерв;
//  - БЕЗОПАСНЫЙ детект: пробник не сбрасывает OSF/A1F/A2F и EN32kHz у DS3231,
//    у DS1307 восстанавливает байт SRAM по адресу 0x0F;
//  - раздельные флаги: rtc_responding / rtc_oscillator_status_ok /
//    rtc_time_valid — это три разных свойства;
//  - TIME_INVALID замораживает расписание;
//  - общая шина Wire1 с Si5351: перепривязка пинов (rtc_bus_restart) и
//    восстановление SDA перед транзакцией, пропуск при beacon_i2c_busy().
//
// Зависимости (для экспорта в сторонние проекты):
//   - Файлы: src/diagnostics.h, src/beacon_state.h, src/board_init.h,
//            src/storage/flash_store.h (<Wire.h>, <hardware/rtc.h>)
//   - Аппаратура/шины: I2C (0x68, Wire/Wire1 по device_DS) или внутренний RTC
//
// Порядок использования (API):
//   1. rtc_dev_init(pWire) — в setup() после board_init();
//   2. rtc_poll() — в loop() (~раз в 30 с) для контроля живости и ревалидации;
//   3. rtc_get_datetime() / rtc_set_datetime() / rtc_epoch() — время и Unix epoch;
//   4. rtc_temperature_x10() — температура DS3231 (регистры 0x11/0x12, °C×10);
//   5. rtc_save_epoch() — перед штатным ребутом при работе от внутреннего RTC.
// ============================================================================
  
#include <Arduino.h>  
#include <Wire.h>  
  
#define RTC_I2C_ADDRESS  0x68  
  
// ----------------------------------------------------------------------------  
// Тип активного RTC  
// ----------------------------------------------------------------------------  
enum RtcType : uint8_t {  
  RTC_NONE = 0,  
  RTC_DS3231,        // основной  
  RTC_DS1307,        // совместимый (детект по SRAM-поведению 0x0F)  
  RTC_INTERNAL       // резерв: внутренний RTC RP2040  
};  
  
// ----------------------------------------------------------------------------  
// Статус RTC — три независимых свойства (спецификация V2.3 п.2)  
// ----------------------------------------------------------------------------  
struct RtcStatus {  
  RtcType type;  
  bool    responding;             // чип отвечает по I2C (ACK)  
  bool    oscillator_status_ok;   // DS1307: CH==0 (генератор разрешён);  
                                  // DS3231: OSF==0 (флаг остановки не уст.)  
                                  // Это СТАТУС, не измерение генерации!  
  bool    time_valid;             // дата/время правдоподобны → расписание  
};  
  
// ----------------------------------------------------------------------------  
// API  
// ----------------------------------------------------------------------------  
  
// Инициализация: детект чипа на шине pWire, проверка статуса,  
// fallback на внутренний RTC. Заполняет rt.rtc_*.  
void rtc_init(TwoWire* pWire);  
  
// Чтение текущего времени. false — RTC недоступен.  
bool rtc_get_datetime(uint16_t* year, uint8_t* mon, uint8_t* day,  
                      uint8_t* hour, uint8_t* min, uint8_t* sec,  
                      uint8_t* wday);   // 1..7, Пн=1  
  
// Установка времени (команды Serial / синхронизация).    
bool rtc_set_datetime(uint16_t year, uint8_t mon, uint8_t day,    
                      uint8_t hour, uint8_t min, uint8_t sec, uint8_t wday);    
  
// Сброс OSF у DS3231 после установки времени.    
bool rtc_clear_osf(void);    
  
// Минуты от полуночи — для планировщика.    
uint16_t rtc_minute_of_day();    
    
// Unix time (секунды от 1970-01-01) — для LogRec.epoch кольцевого лога.    
// 0 — RTC недоступен или время невалидно.    
uint32_t rtc_epoch();    
    
// Температура DS3231 (регистры 0x11/0x12), °C×10.    
// INT16_MIN — чип не DS3231 / шина занята / ошибка чтения.    
int16_t rtc_temperature_x10();    
  
// Текущий статус (копия в rt при init; обновляется rtc_poll()).  
const RtcStatus* rtc_status();  
  
// Периодическая проверка живости RTC из loop() (~раз в 30 с).  
// При потере ответа → rtc_time_valid=false → TIME_INVALID.  
void rtc_poll();  
  
// Активный тип чипа.  
RtcType rtc_type();  

void rtc_dev_init(TwoWire* pWire);       // детект DS3231/DS1307 + fallback  

// добавить рядом с rtc_epoch():  
uint32_t rtc_epoch();  
void     rtc_save_epoch();   // epoch -> паспорт, вызов перед штатным ребутом
