#pragma once
// ============================================================================
// src/sensors/sensors.h — менеджер датчиков климата (через SensorDriver)
// ============================================================================

#include <Arduino.h>
#include "sens_iface.h"

void    sensors_init(void);          // инициализация драйверов и стартовый замер
void    sensors_poll(void);          // неблокирующий фоновый опрос из loop()
void    sensors_measure_now(void);   // принудительный цикл замера (ST_MEASURE)
int16_t sensors_temp_x10(void);      // температура 0.1 °C (DS18B20 -> DS3231, INT16_MIN = нет)
bool    sensors_ds18b20_ok(void);    // true, если DS18B20 активен и валиден
void    sensors_print_stats(void);   // сводка для команд STATS и SENSORS

