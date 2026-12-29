// ============================================================================
// src/gps/gps.cpp — реализация парсера NMEA, синхронизации 1PPS и Maidenhead
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "gps.h"
#include "../beacon_state.h"
#include "../power.h"
#include "../rtc.h"
#include "../storage/config_parser.h"
#include <math.h>

extern BeaconRuntime rt;
extern HwConfig      hw_cfg;

// Авто-режим питания GPS: пробуждение раз в час, лимит поиска спутников 3 мин
#define GPS_AUTO_PERIOD_MS   3600000UL
#define GPS_AUTO_TIMEOUT_MS   180000UL

static SerialUART*     s_uart         = nullptr;
static int8_t          s_rx_pin       = -1;
static int8_t          s_pps_pin      = -1;
static volatile uint32_t s_pps_cnt    = 0;

static bool            s_powered      = false;
static uint32_t        s_pwr_on_ms    = 0;
static uint32_t        s_next_wake_ms = 0;

static bool            s_fix_valid    = false;
static bool            s_ext_fix      = false;
static uint32_t        s_hw_fix_ms    = 0;
static double          s_lat_deg      = 0.0;
static double          s_lon_deg      = 0.0;
static char            s_coords[28]   = "NA";
static char            s_locator[8]   = "NA";
static uint8_t         s_sats_or_fix  = 0;

static char            s_nmea_buf[128];
static uint8_t         s_nmea_len     = 0;

static void gps_pps_isr(void) {
  s_pps_cnt++;
}

// Выбор аппаратного UART0 (Serial1) или UART1 (Serial2) по номеру RX-пина RP2040
static SerialUART* select_uart_for_rx(int8_t rx_pin) {
  if (rx_pin == 1 || rx_pin == 13 || rx_pin == 17 || rx_pin == 29) return &Serial1;
  if (rx_pin == 5 || rx_pin == 9  || rx_pin == 21 || rx_pin == 25) return &Serial2;
  return nullptr;
}

// Расчёт 6-значного Maidenhead QTH-локатора из широты/долготы (градусы)
static void calc_maidenhead(double lat, double lon, char out[8]) {
  if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) {
    strcpy(out, "NA");
    return;
  }
  double adj_lon = lon + 180.0;
  double adj_lat = lat + 90.0;
  if (adj_lon >= 360.0) adj_lon = 359.999999;
  if (adj_lat >= 180.0) adj_lat = 179.999999;

  int f_lon = (int)(adj_lon / 20.0);
  int f_lat = (int)(adj_lat / 10.0);
  adj_lon -= f_lon * 20.0;
  adj_lat -= f_lat * 10.0;

  int s_lon = (int)(adj_lon / 2.0);
  int s_lat = (int)(adj_lat / 1.0);
  adj_lon -= s_lon * 2.0;
  adj_lat -= s_lat * 1.0;

  int sub_lon = (int)(adj_lon * 12.0);
  int sub_lat = (int)(adj_lat * 24.0);

  out[0] = (char)('A' + f_lon);
  out[1] = (char)('A' + f_lat);
  out[2] = (char)('0' + s_lon);
  out[3] = (char)('0' + s_lat);
  out[4] = (char)('A' + sub_lon);
  out[5] = (char)('A' + sub_lat);
  out[6] = 0;
}

// Преобразование NMEA-координаты ddmm.mmmm / dddmm.mmmm в десятичные градусы
static double nmea_to_deg(const char* val, char hemi) {
  if (!val || !*val) return 0.0;
  double raw = atof(val);
  int deg = (int)(raw / 100.0);
  double min = raw - (double)deg * 100.0;
  double res = (double)deg + min / 60.0;
  if (hemi == 'S' || hemi == 's' || hemi == 'W' || hemi == 'w') res = -res;
  return res;
}

// Проверка контрольной суммы NMEA (*HH)
static bool nmea_check_crc(const char* line) {
  if (!line || line[0] != '$') return false;
  const char* star = strchr(line, '*');
  if (!star || strlen(star) < 3) return false;
  uint8_t calc = 0;
  for (const char* p = line + 1; p < star; p++) calc ^= (uint8_t)(*p);
  unsigned int got = 0;
  if (sscanf(star + 1, "%2x", &got) != 1) return false;
  return calc == (uint8_t)got;
}

// День недели (1=Пн..7=Вс) по дате Григорианского календаря (алгоритм Сакамото)
static uint8_t calc_dow_1_7(uint16_t y, uint8_t m, uint8_t d) {
  static const uint8_t t[] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
  uint16_t yy = y;
  if (m < 3) yy -= 1;
  uint8_t w = (uint8_t)((yy + yy / 4 - yy / 100 + yy / 400 + t[m - 1] + d) % 7);
  return (w == 0) ? 7 : w; // 0 (Вс) -> 7, 1 (Пн) -> 1
}

// Разбор предложения $GPRMC / $GNRMC
static void parse_rmc(char* line) {
  // Поля: 0=$GxRMC, 1=hhmmss.ss, 2=A/V, 3=lat, 4=N/S, 5=lon, 6=E/W, 7=spd, 8=cog, 9=ddmmyy
  char* f[13] = { nullptr };
  uint8_t nf = 0;
  char* p = line;
  while (p && nf < 13) {
    f[nf++] = p;
    char* c = strchr(p, ',');
    if (!c) break;
    *c = 0;
    p = c + 1;
  }
  if (nf < 10 || !f[2] || f[2][0] != 'A') return;

  double lat = nmea_to_deg(f[3], f[4] ? f[4][0] : 'N');
  double lon = nmea_to_deg(f[5], f[6] ? f[6][0] : 'E');
  s_lat_deg = lat;
  s_lon_deg = lon;
  s_fix_valid = true;
  s_ext_fix = false;
  s_hw_fix_ms = millis();
  s_sats_or_fix = 1;

  uint32_t lat_x100k = (uint32_t)(fabs(lat) * 100000.0 + 0.5);
  uint32_t lon_x100k = (uint32_t)(fabs(lon) * 100000.0 + 0.5);
  snprintf(s_coords, sizeof(s_coords), "%lu.%05lu%c %lu.%05lu%c",
           (unsigned long)(lat_x100k / 100000UL), (unsigned long)(lat_x100k % 100000UL),
           (lat >= 0.0 ? 'N' : 'S'),
           (unsigned long)(lon_x100k / 100000UL), (unsigned long)(lon_x100k % 100000UL),
           (lon >= 0.0 ? 'E' : 'W'));
  calc_maidenhead(lat, lon, s_locator);

  // Синхронизация времени RTC (если поля времени и даты заполнены)
  if (f[1] && strlen(f[1]) >= 6 && f[9] && strlen(f[9]) >= 6) {
    uint8_t hh = (uint8_t)((f[1][0] - '0') * 10 + (f[1][1] - '0'));
    uint8_t mm = (uint8_t)((f[1][2] - '0') * 10 + (f[1][3] - '0'));
    uint8_t ss = (uint8_t)((f[1][4] - '0') * 10 + (f[1][5] - '0'));

    uint8_t dd = (uint8_t)((f[9][0] - '0') * 10 + (f[9][1] - '0'));
    uint8_t mo = (uint8_t)((f[9][2] - '0') * 10 + (f[9][3] - '0'));
    uint16_t yy = (uint16_t)(2000 + (f[9][4] - '0') * 10 + (f[9][5] - '0'));

    if (hh < 24 && mm < 60 && ss < 60 && dd >= 1 && dd <= 31 && mo >= 1 && mo <= 12) {
      uint16_t ry; uint8_t rmo, rd, rh, rmi, rse, rwd;
      bool need_sync = !rtc_get_datetime(&ry, &rmo, &rd, &rh, &rmi, &rse, &rwd);
      if (!need_sync) {
        int32_t dt = abs(((int32_t)hh * 3600 + mm * 60 + ss) - ((int32_t)rh * 3600 + rmi * 60 + rse));
        if (ry != yy || rmo != mo || rd != dd || dt > 2) need_sync = true;
      }
      if (need_sync) {
        uint8_t dow = calc_dow_1_7(yy, mo, dd);
        if (rtc_set_datetime(yy, mo, dd, hh, mm, ss, dow)) {
          rtc_clear_osf();
          Serial.printf("[GPS] RTC синхронизирован: %04u-%02u-%02u %02u:%02u:%02u UTC\r\n",
                        yy, mo, dd, hh, mm, ss);
        }
      }
    }
  }

  // В режиме "1: Авто" после успешного захвата координат и времени обесточиваем GPS до следующего цикла
  if (hw_cfg.pin_pwr_gps >= 0 && hw_cfg.pwr_gps_mode == 1 && s_powered) {
    power_set_gps(false);
    s_powered = false;
    s_next_wake_ms = millis() + GPS_AUTO_PERIOD_MS;
    Serial.printf("[GPS] Фикс получен (%s, %s) — питание GPS снято на 1 ч\r\n", s_coords, s_locator);
  }
}

void gps_init(void) {
  if (s_pps_pin >= 0) {
    detachInterrupt(digitalPinToInterrupt(s_pps_pin));
    s_pps_pin = -1;
  }
  if (s_uart) {
    s_uart->end();
    s_uart = nullptr;
  }
  s_rx_pin   = -1;
  s_nmea_len = 0;

  if (hw_cfg.pin_gps_pps >= 0 && hw_cfg.pin_gps_pps < 30) {
    s_pps_pin = hw_cfg.pin_gps_pps;
    pinMode(s_pps_pin, INPUT);
    attachInterrupt(digitalPinToInterrupt(s_pps_pin), gps_pps_isr, RISING);
  }

  if (hw_cfg.pin_gps_rx < 0) {
    power_set_gps(false);
    s_powered = false;
    return;
  }

  SerialUART* u = select_uart_for_rx(hw_cfg.pin_gps_rx);
  if (!u) {
    Serial.printf("[GPS] PIN_GPS_RX=%d не является аппаратным UART RX (1,5,9,13,17,21,25,29)\r\n",
                  (int)hw_cfg.pin_gps_rx);
    return;
  }

  s_rx_pin = hw_cfg.pin_gps_rx;
  s_uart   = u;
  s_uart->setRX((uint8_t)s_rx_pin);
  s_uart->begin(9600);

  if (hw_cfg.pin_pwr_gps >= 0 && hw_cfg.pwr_gps_mode == 0) {
    power_set_gps(false);
    s_powered = false;
  } else {
    power_set_gps(true);
    s_powered = true;
    s_pwr_on_ms = millis();
  }
}

void gps_poll(void) {
  if (!s_uart) return;
  uint32_t now = millis();

  // Управление режимом питания "1: Авто"
  if (hw_cfg.pin_pwr_gps >= 0 && hw_cfg.pwr_gps_mode == 1) {
    if (s_powered) {
      if ((uint32_t)(now - s_pwr_on_ms) >= GPS_AUTO_TIMEOUT_MS) {
        power_set_gps(false);
        s_powered = false;
        s_next_wake_ms = now + GPS_AUTO_PERIOD_MS;
        Serial.println(F("[GPS] Таймаут захвата спутников (3 мин) — питание GPS снято"));
      }
    } else if ((int32_t)(now - s_next_wake_ms) >= 0) {
      power_set_gps(true);
      s_powered = true;
      s_pwr_on_ms = now;
      s_nmea_len = 0;
    }
  }

  while (s_uart->available()) {
    char c = (char)s_uart->read();
    if (c == '$') {
      s_nmea_len = 0;
      s_nmea_buf[s_nmea_len++] = c;
    } else if (c == '\r' || c == '\n') {
      if (s_nmea_len > 6) {
        s_nmea_buf[s_nmea_len] = 0;
        if (nmea_check_crc(s_nmea_buf) &&
            (strncmp(s_nmea_buf, "$GPRMC,", 7) == 0 || strncmp(s_nmea_buf, "$GNRMC,", 7) == 0)) {
          parse_rmc(s_nmea_buf);
        }
      }
      s_nmea_len = 0;
    } else if (s_nmea_len > 0 && s_nmea_len < sizeof(s_nmea_buf) - 1) {
      s_nmea_buf[s_nmea_len++] = c;
    }
  }
}

bool gps_set_external(double lat_deg, double lon_deg) {
  if (isnan(lat_deg) || isnan(lon_deg) ||
      lat_deg < -90.0 || lat_deg > 90.0 ||
      lon_deg < -180.0 || lon_deg > 180.0) {
    return false;
  }
  // Приоритет у аппаратного GPS-модуля, если он выдавал фикс в последние 5 минут
  if (s_fix_valid && !s_ext_fix && s_hw_fix_ms != 0 &&
      (uint32_t)(millis() - s_hw_fix_ms) < 300000UL) {
    return true;
  }
  s_lat_deg = lat_deg;
  s_lon_deg = lon_deg;
  s_fix_valid = true;
  s_ext_fix = true;
  s_sats_or_fix = 1;
  uint32_t lat_x100k = (uint32_t)(fabs(lat_deg) * 100000.0 + 0.5);
  uint32_t lon_x100k = (uint32_t)(fabs(lon_deg) * 100000.0 + 0.5);
  snprintf(s_coords, sizeof(s_coords), "%lu.%05lu%c %lu.%05lu%c",
           (unsigned long)(lat_x100k / 100000UL), (unsigned long)(lat_x100k % 100000UL),
           (lat_deg >= 0.0 ? 'N' : 'S'),
           (unsigned long)(lon_x100k / 100000UL), (unsigned long)(lon_x100k % 100000UL),
           (lon_deg >= 0.0 ? 'E' : 'W'));
  calc_maidenhead(lat_deg, lon_deg, s_locator);
  return true;
}

bool        gps_has_fix(void)     { return s_fix_valid; }
const char* gps_coords_str(void)  { return s_fix_valid ? s_coords  : "NA"; }
const char* gps_locator_str(void) { return s_fix_valid ? s_locator : "NA"; }
uint32_t    gps_pps_count(void)   { return s_pps_cnt; }

void gps_print_stats(void) {
  Serial.println(F("--- Навигация GPS ---"));
  if (hw_cfg.pin_gps_rx < 0 && !s_ext_fix) {
    Serial.println(F(" GPS RX         : отключён ([PIN_GPS_RX]=-1)"));
    return;
  }
  if (hw_cfg.pin_gps_rx >= 0) {
    Serial.printf(" Пины (RX/PPS)  : GP%d / %d (PWR=%d, mode=%u)\r\n",
                  (int)hw_cfg.pin_gps_rx, (int)hw_cfg.pin_gps_pps,
                  (int)hw_cfg.pin_pwr_gps, (unsigned)hw_cfg.pwr_gps_mode);
  }
  Serial.printf(" Источник / Фикс: %s / %s (PPS=%lu)\r\n",
                s_ext_fix ? "Внешний (Панель)" : "NEO UART",
                s_fix_valid ? "VALID (A)" : "ПОИСК (V)",
                (unsigned long)s_pps_cnt);
  Serial.printf(" Координаты     : %s\r\n", gps_coords_str());
  Serial.printf(" QTH-локатор    : %s\r\n", gps_locator_str());
}

