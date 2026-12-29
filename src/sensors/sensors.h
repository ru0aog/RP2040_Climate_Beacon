#pragma once
// ============================================================================
// src/sensors/sensors.h — драйверы AHT20, BME/BMP280/180, DS18B20 (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Спецификация:
//  - Единый диспетчер датчиков климата: Bosch BME280/BMP280/BMP180 (I2C),
//    AHT20 (I2C), DS18B20 (1-Wire) и резервный встроенный датчик DS3231;
//  - Приоритетная сборка показаний: температура (DS18B20 -> BME/BMP -> AHT20
//    -> DS3231), влажность (AHT20 -> BME280), давление (BME/BMP);
//  - Защита разделяемых шин I2C: запрет отсечки питания PIN_PWR_BM при
//    совпадении шины с RTC или OLED и блокировка опроса при занятости I2C
//    синтезатором во время активной передачи.
//
// Зависимости:
//   - Файлы: src/sensors/sens_iface.h, src/sensors/ds18b20.h,
//            src/beacon_state.h, src/diagnostics.h, src/board_init.h,
//            src/rtc.h, src/power.h, src/storage/config_parser.h,
//            src/storage/log_ring.h (<Wire.h>)
//   - Аппаратура/шины: I2C0 / I2C1 (device_BM, device_AH), 1-Wire (pin_1wire),
//     GPIO ключа питания датчиков (pin_pwr_bm)
//
// Порядок использования (API):
//   1. sensors_init() — поиск и инициализация датчиков в setup();
//   2. sensors_poll() — фоновый периодический опрос в главном цикле loop();
//   3. sensors_measure() / sensors_measure_now() — синхронный цикл замера
//      для накопителя статистики климата и автомата состояний;
//   4. sensors_temp_x10() / sensors_humid_x10() / sensors_press_x10() —
//      чтение последних показаний для макросов эфира, OLED и лога;
//   5. sensors_telemetry() / sensors_print_stats() — форматирование строки
//      сводки и вывод диагностики в консоль.
// ============================================================================

#include <Arduino.h>
#include "sens_iface.h"

enum SensorKind : uint8_t {
  SENS_NONE   = 0,
  SENS_BME280 = 1,
  SENS_BMP280 = 2,
  SENS_BMP180 = 3,
  SENS_AHT20  = 4,
  SENS_DS18B20 = 5
};

struct SensorData {
  bool  valid;
  float temp_c;     // NAN = нет
  float press_hpa;  // NAN = нет (гПа)
  float humid_pct;  // NAN = нет (%)
};

uint8_t  sensors_init(void);             // инициализация всех найденных датчиков (битовая маска SensorKind)
void     sensors_poll(void);             // фоновый периодический опрос в loop()
bool     sensors_measure(SensorData* out); // синхронный замер для climate.cpp
void     sensors_measure_now(void);      // замер для автомата ST_MEASURE

// Геттеры последних актуальных показаний для шаблонов эфира и OLED
int16_t  sensors_temp_x10(void);         // °C × 10 (INT16_MIN = нет)
uint16_t sensors_humid_x10(void);        // % × 10 (UINT16_MAX = нет)
uint16_t sensors_press_x10(void);        // гПа × 10 (UINT16_MAX = нет)
uint16_t sensors_press_mmhg_x10(void);   // мм рт. ст. × 10 (UINT16_MAX = нет)
bool     sensors_ds18b20_ok(void);       // true, если DS18B20 активен и валиден

// Управление питанием датчиков
bool     sensors_power_switchable(void);
void     sensors_power_on(void);
void     sensors_power_off(void);

// Форматирование телеметрии и диагностика
void     sensors_telemetry(const SensorData* d, char* buf, uint8_t buf_size);
void     sensors_telemetry_last(char* buf, uint8_t buf_size);
void     sensors_print_stats(void);

