#pragma once
// ============================================================================
// src/gps/gps.h — драйвер NMEA GPS-приёмника (u-blox NEO-6M/7M/8M) + 1PPS
// ============================================================================

#include <Arduino.h>

void        gps_init(void);             // инициализация UART RX, 1PPS и питания GPS
void        gps_poll(void);             // посимвольный разбор NMEA из loop() и контроль питания
bool        gps_has_fix(void);          // true, если получен валидный фикс (NMEA или внешний)
bool        gps_set_external(double lat_deg, double lon_deg); // запись координат со смартфона (SETGPS)
const char* gps_coords_str(void);       // строка координат "56.0124N 92.8526E" или "NA"
const char* gps_locator_str(void);      // 6-значный QTH-локатор по GPS "NO66AA" или "NA"
uint32_t    gps_pps_count(void);        // счётчик импульсов 1PPS (если задан [PIN_GPS_PPS])
void        gps_print_stats(void);      // сводка состояния GPS в Serial (команда GPS / STATS)

