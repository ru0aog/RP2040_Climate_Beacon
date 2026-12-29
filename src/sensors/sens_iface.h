#pragma once
// ============================================================================
// src/sensors/sens_iface.h — единый интерфейс драйверов датчиков климата
// ============================================================================

#include <Arduino.h>

// Снимок показаний датчика (INT16_MIN / INT32_MIN / UINT16_MAX = канал не поддерживается)
struct SensorReading {
  bool     valid;
  int16_t  temp_x10;      // температура в 0.1 °C (+245 = +24.5 °C)
  uint16_t humidity_x10;  // влажность в 0.1 % (UINT16_MAX = нет канала)
  int32_t  pressure_pa;   // давление в Па (INT32_MIN = нет канала)
};

// Контракт драйвера датчика (по образцу Mode / VfoBackend)
struct SensorDriver {
  const char* name;                        // имя для диагностики ("DS18B20", "BMP280", "AHT20")
  bool (*init)(void);                      // поиск и инициализация; true = датчик найден
  bool (*start_measure)(void);             // запуск замера; true = замер запущен
  uint16_t (*conv_time_ms)(void);          // время преобразования, мс (например, 760 для DS18B20)
  bool (*read_result)(SensorReading* out); // чтение результата после готовности
};

