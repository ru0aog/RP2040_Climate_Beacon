// ============================================================================
// src/sensors/sensors.cpp — реализация опроса AHT20, BME/BMP280/180 и DS18B20
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "sensors.h"
#include "ds18b20.h"
#include "../diagnostics.h"
#include "../beacon_state.h"
#include "../board_init.h"
#include "../rtc.h"
#include "../power.h"
#include "../storage/config_parser.h"
#include "../storage/log_ring.h"
#include <Wire.h>
#include <math.h>

extern BeaconRuntime rt;
extern HwConfig      hw_cfg;

#define AHT20_ADDR    0x38
#define BME_ADDR_LOW  0x76
#define BME_ADDR_HIGH 0x77

static TwoWire*            s_wire        = nullptr;
static const uint8_t*      s_dev         = nullptr;
static uint8_t             s_found       = 0;
static uint8_t             s_bme_addr    = 0;
static uint8_t             s_bme_kind    = SENS_NONE;
static uint8_t             s_aht_addr    = AHT20_ADDR;
static bool                s_shared_bus  = false;
static const SensorDriver* s_ds_drv      = nullptr;
static bool                s_ds_ok       = false;

static SensorData          s_last_data   = { false, NAN, NAN, NAN };
static uint32_t            s_next_poll_ms = 0;

// Калибровочные коэффициенты BME280 / BMP280
static uint16_t dig_T1; static int16_t dig_T2, dig_T3;
static uint16_t dig_P1; static int16_t dig_P2, dig_P3, dig_P4, dig_P5,
                                    dig_P6, dig_P7, dig_P8, dig_P9;
static uint8_t  dig_H1, dig_H3; static int16_t dig_H2, dig_H4, dig_H5;
static int8_t   dig_H6;
static int32_t  t_fine;

// Калибровочные коэффициенты BMP180
static int16_t  ac1, ac2, ac3, b1_180, b2_180, mb, mc, md;
static uint16_t ac4, ac5, ac6;

// ============================================================================
// I2C-примитивы
// ============================================================================
static bool wr8(uint8_t addr, uint8_t reg, uint8_t val) {
  s_wire->beginTransmission(addr);
  s_wire->write(reg); s_wire->write(val);
  return s_wire->endTransmission() == 0;
}

static bool rd_n(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t n) {
  s_wire->beginTransmission(addr);
  s_wire->write(reg);
  if (s_wire->endTransmission(false) != 0) return false;
  if (s_wire->requestFrom(addr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = s_wire->read();
  return true;
}

static void sensors_bus_restart(void) {
  if (!s_dev || !s_wire) return;
  s_wire->end();
  i2c_bus_recovery(s_dev[2], s_dev[3]);
  s_wire->setSDA(s_dev[2]);
  s_wire->setSCL(s_dev[3]);
  s_wire->begin();
  s_wire->setClock(100000);
  s_wire->setTimeout(50);
}

// ============================================================================
// Питание датчиков
// ============================================================================
bool sensors_power_switchable(void) {
  return (hw_cfg.pin_pwr_bm >= 0) && !s_shared_bus;
}

void sensors_power_on(void) {
  if (hw_cfg.pin_pwr_bm >= 0) {
    pinMode(hw_cfg.pin_pwr_bm, OUTPUT);
    digitalWrite(hw_cfg.pin_pwr_bm, HIGH);
    delay(50);
  }
}

void sensors_power_off(void) {
  if (!sensors_power_switchable()) return;
  digitalWrite(hw_cfg.pin_pwr_bm, LOW);
}

// ============================================================================
// Bosch BME280 / BMP280 / BMP180
// ============================================================================
static uint8_t detect_bosch(uint8_t addr) {
  uint8_t id = 0;
  if (!rd_n(addr, 0xD0, &id, 1)) return SENS_NONE;
  if (id == 0x60) return SENS_BME280;
  if (id == 0x58) return SENS_BMP280;
  if (id == 0x55) return SENS_BMP180;
  return SENS_NONE;
}

static void bme_read_calib(void) {
  if (s_bme_kind == SENS_BMP180) {
    uint8_t c[22];
    if (!rd_n(s_bme_addr, 0xAA, c, 22)) return;
    ac1    = (int16_t)((c[0]  << 8) | c[1]);
    ac2    = (int16_t)((c[2]  << 8) | c[3]);
    ac3    = (int16_t)((c[4]  << 8) | c[5]);
    ac4    = (uint16_t)((c[6] << 8) | c[7]);
    ac5    = (uint16_t)((c[8] << 8) | c[9]);
    ac6    = (uint16_t)((c[10]<< 8) | c[11]);
    b1_180 = (int16_t)((c[12] << 8) | c[13]);
    b2_180 = (int16_t)((c[14] << 8) | c[15]);
    mb     = (int16_t)((c[16] << 8) | c[17]);
    mc     = (int16_t)((c[18] << 8) | c[19]);
    md     = (int16_t)((c[20] << 8) | c[21]);
    return;
  }

  uint8_t c[26];
  if (!rd_n(s_bme_addr, 0x88, c, 26)) return;
  dig_T1 = c[0] | (c[1] << 8);
  dig_T2 = c[2] | (c[3] << 8);  dig_T3 = c[4] | (c[5] << 8);
  dig_P1 = c[6] | (c[7] << 8);
  dig_P2 = c[8] | (c[9] << 8);  dig_P3 = c[10] | (c[11] << 8);
  dig_P4 = c[12] | (c[13] << 8); dig_P5 = c[14] | (c[15] << 8);
  dig_P6 = c[16] | (c[17] << 8); dig_P7 = c[18] | (c[19] << 8);
  dig_P8 = c[20] | (c[21] << 8); dig_P9 = c[22] | (c[23] << 8);
  dig_H1 = c[25];
  if (s_bme_kind == SENS_BME280) {
    uint8_t h[7];
    if (rd_n(s_bme_addr, 0xE1, h, 7)) {
      dig_H2 = h[0] | (h[1] << 8);
      dig_H3 = h[2];
      dig_H4 = (h[3] << 4) | (h[4] & 0x0F);
      dig_H5 = (h[5] << 4) | (h[4] >> 4);
      dig_H6 = h[6];
    }
  }
}

static bool bmp180_read(SensorData* d) {
  if (!wr8(s_bme_addr, 0xF4, 0x2E)) return false;
  delay(5);
  uint8_t tb[2];
  if (!rd_n(s_bme_addr, 0xF6, tb, 2)) return false;
  int32_t ut = ((int32_t)tb[0] << 8) | tb[1];

  if (!wr8(s_bme_addr, 0xF4, 0x34)) return false;
  delay(5);
  uint8_t pb[2];
  if (!rd_n(s_bme_addr, 0xF6, pb, 2)) return false;
  int32_t up = ((int32_t)pb[0] << 8) | pb[1];

  int32_t x1 = ((ut - (int32_t)ac6) * (int32_t)ac5) >> 15;
  int32_t x2 = ((int32_t)mc << 11) / (x1 + md);
  int32_t b5 = x1 + x2;
  d->temp_c = ((b5 + 8) >> 4) / 10.0f;

  int32_t b6 = b5 - 4000;
  x1 = ((int32_t)b2_180 * ((b6 * b6) >> 12)) >> 11;
  x2 = ((int32_t)ac2 * b6) >> 11;
  int32_t x3 = x1 + x2;
  int32_t b3 = (((int32_t)ac1 * 4 + x3) + 2) >> 2;
  x1 = ((int32_t)ac3 * b6) >> 13;
  x2 = ((int32_t)b1_180 * ((b6 * b6) >> 12)) >> 16;
  x3 = ((x1 + x2) + 2) >> 2;
  uint32_t b4 = ((uint32_t)ac4 * (uint32_t)(x3 + 32768)) >> 15;
  uint32_t b7 = (uint32_t)(up - b3) * 50000UL;
  int32_t p = (b7 < 0x80000000UL) ? (int32_t)((b7 * 2) / b4) : (int32_t)((b7 / b4) * 2);
  x1 = (p >> 8) * (p >> 8);
  x1 = (x1 * 3038) >> 16;
  x2 = (-7357 * p) >> 16;
  p = p + ((x1 + x2 + 3791) >> 4);
  d->press_hpa = (float)p / 100.0f;
  return true;
}

static bool bme_read(SensorData* d) {
  if (s_bme_kind == SENS_BMP180) return bmp180_read(d);

  // При подаче питания чип мог сброситься в sleep — убедимся, что ctrl_meas активен
  if (s_bme_kind == SENS_BME280) wr8(s_bme_addr, 0xF2, 0x01);
  wr8(s_bme_addr, 0xF4, 0x27);
  delay(10);

  uint8_t raw[8];
  uint8_t n = (s_bme_kind == SENS_BME280) ? 8 : 6;
  if (!rd_n(s_bme_addr, 0xF7, raw, n)) return false;

  int32_t adc_T = ((int32_t)raw[3] << 12) | ((int32_t)raw[4] << 4) | (raw[5] >> 4);
  int32_t adc_P = ((int32_t)raw[0] << 12) | ((int32_t)raw[1] << 4) | (raw[2] >> 4);

  int32_t v1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * dig_T2) >> 11;
  int32_t v2 = (((((adc_T >> 4) - dig_T1) * ((adc_T >> 4) - dig_T1)) >> 12)
                * dig_T3) >> 14;
  t_fine = v1 + v2;
  d->temp_c = ((t_fine * 5 + 128) >> 8) / 100.0f;

  int64_t p1 = t_fine - 128000;
  int64_t p2 = p1 * p1 * (int64_t)dig_P6;
  p2 += (p1 * (int64_t)dig_P5) << 17;
  p2 += ((int64_t)dig_P4) << 35;
  p1 = ((p1 * p1 * (int64_t)dig_P3) >> 8) + ((p1 * (int64_t)dig_P2) << 12);
  p1 = (((((int64_t)1) << 47) + p1) * (int64_t)dig_P1) >> 33;
  if (p1 == 0) return false;
  int64_t p = 1048576 - adc_P;
  p = (((p << 31) - p2) * 3125) / p1;
  p1 = ((int64_t)dig_P9 * (p >> 13) * (p >> 13)) >> 25;
  p2 = ((int64_t)dig_P8 * p) >> 19;
  p = ((p + p1 + p2) >> 8) + ((int64_t)dig_P7 << 4);
  d->press_hpa = (float)p / 25600.0f;

  if (s_bme_kind == SENS_BME280 && n == 8) {
    int32_t adc_H = ((int32_t)raw[6] << 8) | raw[7];
    int32_t v = t_fine - 76800;
    v = (((((adc_H << 14) - ((int32_t)dig_H4 << 20)
          - ((int32_t)dig_H5 * v)) + 16384) >> 15)
        * (((((((v * dig_H6) >> 10)
          * (((v * (int32_t)dig_H3) >> 11) + 32768)) >> 10) + 2097152)
          * dig_H2 + 8192) >> 14));
    v -= (((((v >> 15) * (v >> 15)) >> 7) * (int32_t)dig_H1) >> 4);
    v = constrain(v, 0, 419430400);
    d->humid_pct = (v >> 12) / 1024.0f;
  }
  return true;
}

// ============================================================================
// AHT20
// ============================================================================
static bool aht20_present(void) {
  s_wire->beginTransmission(s_aht_addr);
  return s_wire->endTransmission() == 0;
}

static bool aht20_read(SensorData* d) {
  s_wire->beginTransmission(s_aht_addr);
  s_wire->write(0xAC); s_wire->write(0x33); s_wire->write(0x00);
  if (s_wire->endTransmission() != 0) return false;
  delay(80);

  uint8_t b[6];
  if (s_wire->requestFrom(s_aht_addr, (uint8_t)6) != 6) return false;
  for (uint8_t i = 0; i < 6; i++) b[i] = s_wire->read();
  if (b[0] & 0x80) return false;

  uint32_t rh = ((uint32_t)(b[1]) << 12) | ((uint32_t)b[2] << 4) | (b[3] >> 4);
  uint32_t tt = (((uint32_t)(b[3] & 0x0F)) << 16) | ((uint32_t)b[4] << 8) | b[5];
  d->humid_pct = rh * 100.0f / 1048576.0f;
  d->temp_c    = tt * 200.0f / 1048576.0f - 50.0f;
  return true;
}

// ============================================================================
// Инициализация и опрос
// ============================================================================
uint8_t sensors_init(void) {
  s_found     = 0;
  s_bme_addr  = 0;
  s_bme_kind  = SENS_NONE;
  s_ds_drv    = nullptr;
  s_ds_ok     = false;
  s_last_data = { false, NAN, NAN, NAN };

  const uint8_t* dev = (device_BM[0] == 1) ? device_BM
                     : (device_AH[0] == 1) ? device_AH : nullptr;
  s_dev = dev;

  bool share_ds = (device_DS[0] == 1) && dev &&
                  (device_DS[1] == dev[1]) && (device_DS[2] == dev[2]) && (device_DS[3] == dev[3]);
  bool share_dl = (device_DL[0] == 1) && dev &&
                  (device_DL[1] == dev[1]) && (device_DL[2] == dev[2]) && (device_DL[3] == dev[3]);
  s_shared_bus = share_ds || share_dl;

  sensors_power_on();

  if (dev) {
    s_wire = (dev[1] == 0) ? &Wire : &Wire1;
    s_wire->end();
    i2c_bus_recovery(dev[2], dev[3]);
    s_wire->setSDA(dev[2]);
    s_wire->setSCL(dev[3]);
    s_wire->begin();
    s_wire->setClock(100000);
    s_wire->setTimeout(50);
  } else {
    s_wire = &Wire;
    s_wire->setTimeout(50);
  }

  // 1. Bosch BME280 / BMP280 / BMP180
  uint8_t bm_try[2];
  uint8_t bm_n = 0;
  if (device_BM[0] == 1) {
    bm_try[bm_n++] = device_BM[4];
  } else {
    bm_try[bm_n++] = BME_ADDR_LOW;
    bm_try[bm_n++] = BME_ADDR_HIGH;
  }

  for (uint8_t i = 0; i < bm_n; i++) {
    uint8_t k = detect_bosch(bm_try[i]);
    if (k != SENS_NONE) {
      s_bme_addr = bm_try[i];
      s_bme_kind = k;
      s_found |= (1u << k);
      bme_read_calib();
      if (k == SENS_BME280) wr8(s_bme_addr, 0xF2, 0x01);
      if (k != SENS_BMP180) wr8(s_bme_addr, 0xF4, 0x27);
      Serial.printf("[SENS] Bosch id=%u обнаружен по адресу 0x%02X\r\n", (unsigned)k, s_bme_addr);
      break;
    }
  }

  // 2. AHT20
  if (device_AH[0] == 1) s_aht_addr = device_AH[4];
  if (aht20_present()) {
    s_found |= (1u << SENS_AHT20);
    s_wire->beginTransmission(s_aht_addr);
    s_wire->write(0xBE); s_wire->write(0x08); s_wire->write(0x00);
    s_wire->endTransmission();
    delay(10);
    Serial.printf("[SENS] AHT20 обнаружен по адресу 0x%02X\r\n", s_aht_addr);
  }

  // 3. DS18B20 (1-Wire)
  if (hw_cfg.pin_1wire >= 0) {
    const SensorDriver* drv = sensor_ds18b20();
    if (drv && drv->init && drv->init()) {
      s_ds_drv = drv;
      s_found |= (1u << SENS_DS18B20);
      Serial.printf("[SENS] DS18B20 обнаружен на GP%d\r\n", (int)hw_cfg.pin_1wire);
    } else {
      Serial.printf("[SENS] GP%d: DS18B20 не ответил\r\n", (int)hw_cfg.pin_1wire);
    }
  }

  sensors_power_off();

  // Начальный замер, чтобы макросы и OLED сразу имели свежие значения
  SensorData init_d;
  if (sensors_measure(&init_d)) s_last_data = init_d;
  s_next_poll_ms = millis() + 30000UL;

  int16_t rtc_t = rtc_temperature_x10();
  rt.sensors_ready = (s_found != 0) || (rtc_t != INT16_MIN);
  if (!rt.sensors_ready) diag_event(EV_SENSOR_ERROR, 0);
  return s_found;
}

bool sensors_measure(SensorData* out) {
  if (!out) return false;
  if (beacon_i2c_busy()) return false;

  out->valid     = false;
  out->temp_c    = NAN;
  out->press_hpa = NAN;
  out->humid_pct = NAN;

  bool need_power = (hw_cfg.pin_pwr_bm >= 0) && (s_found != 0);
  if (need_power) sensors_power_on();

  bool ok = false;

  // Запускаем преобразование DS18B20 заранее, пока читаем I2C-датчики
  bool ds_started = false;
  uint32_t ds_t0 = 0;
  uint16_t ds_wait = 760u;
  if (s_ds_drv && s_ds_drv->start_measure && s_ds_drv->start_measure()) {
    ds_started = true;
    ds_t0 = millis();
    if (s_ds_drv->conv_time_ms) ds_wait = s_ds_drv->conv_time_ms();
  }

  // Читаем I2C-датчики (Bosch + AHT20)
  if (s_bme_addr || (s_found & (1u << SENS_AHT20))) {
    sensors_bus_restart();
    if (s_bme_addr) {
      SensorData b = { false, NAN, NAN, NAN };
      if (bme_read(&b)) {
        out->temp_c    = b.temp_c;
        out->press_hpa = b.press_hpa;
        if (!isnan(b.humid_pct)) out->humid_pct = b.humid_pct;
        ok = true;
      }
    }
    if (s_found & (1u << SENS_AHT20)) {
      SensorData a = { false, NAN, NAN, NAN };
      if (aht20_read(&a)) {
        if (isnan(out->temp_c)) out->temp_c = a.temp_c;
        if (!isnan(a.humid_pct)) out->humid_pct = a.humid_pct; // приоритет AHT20 по влажности
        ok = true;
      }
    }
  }

  // Дожидаемся и читаем DS18B20 (приоритет по наружной температуре)
  s_ds_ok = false;
  if (ds_started && s_ds_drv->read_result) {
    uint32_t el = millis() - ds_t0;
    if (el < ds_wait) delay(ds_wait - el);
    SensorReading r = { false, INT16_MIN, UINT16_MAX, INT32_MIN };
    if (s_ds_drv->read_result(&r) && r.valid && r.temp_x10 != INT16_MIN) {
      out->temp_c = r.temp_x10 / 10.0f;
      s_ds_ok = true;
      ok = true;
    }
  }

  if (need_power) sensors_power_off();

  // Резерв температуры по DS3231, если внешние термодатчики отсутствуют
  if (isnan(out->temp_c)) {
    int16_t rt_t = rtc_temperature_x10();
    if (rt_t != INT16_MIN) {
      out->temp_c = rt_t / 10.0f;
      ok = true;
    }
  }

  out->valid = ok;
  if (ok) {
    s_last_data = *out;
    rt.sensors_ready = true;
  } else {
    diag_event(EV_SENSOR_ERROR, 1);
  }
  return ok;
}

void sensors_poll(void) {
  if (rt.is_transmitting || beacon_i2c_busy()) return;
  uint32_t now = millis();
  if ((int32_t)(now - s_next_poll_ms) >= 0) {
    s_next_poll_ms = now + 30000UL;
    SensorData d;
    sensors_measure(&d);
  }
}

void sensors_measure_now(void) {
  SensorData d;
  sensors_measure(&d);
  s_next_poll_ms = millis() + 30000UL;
}

// ============================================================================
// Геттеры актуальных значений
// ============================================================================
int16_t sensors_temp_x10(void) {
  if (s_last_data.valid && !isnan(s_last_data.temp_c)) {
    return (int16_t)lroundf(s_last_data.temp_c * 10.0f);
  }
  return rtc_temperature_x10();
}

uint16_t sensors_humid_x10(void) {
  if (s_last_data.valid && !isnan(s_last_data.humid_pct)) {
    float h = constrain(s_last_data.humid_pct, 0.0f, 100.0f);
    return (uint16_t)lroundf(h * 10.0f);
  }
  return UINT16_MAX;
}

uint16_t sensors_press_x10(void) {
  if (s_last_data.valid && !isnan(s_last_data.press_hpa) && s_last_data.press_hpa > 100.0f) {
    return (uint16_t)lroundf(s_last_data.press_hpa * 10.0f);
  }
  return UINT16_MAX;
}

uint16_t sensors_press_mmhg_x10(void) {
  uint16_t hpa10 = sensors_press_x10();
  if (hpa10 == UINT16_MAX) return UINT16_MAX;
  return (uint16_t)(((uint32_t)hpa10 * 75006UL + 50000UL) / 100000UL);
}

bool sensors_ds18b20_ok(void) {
  return s_ds_ok;
}

// ============================================================================
// Телеметрия и диагностика
// ============================================================================
void sensors_telemetry(const SensorData* d, char* buf, uint8_t buf_size) {
  if (!d || !d->valid) {
    snprintf(buf, buf_size, "CLIMATE_ERROR");
    return;
  }
  char t[16] = "NA", p[16] = "NA", h[16] = "NA", tmp[12];
  if (!isnan(d->temp_c))    { dtostrf(d->temp_c, 0, 1, tmp);              snprintf(t, sizeof(t), "%sC", tmp); }
  if (!isnan(d->press_hpa)) { dtostrf(d->press_hpa * 0.75006f, 0, 1, tmp); snprintf(p, sizeof(p), "%sMM", tmp); }
  if (!isnan(d->humid_pct)) { dtostrf(d->humid_pct, 0, 1, tmp);           snprintf(h, sizeof(h), "%s%%", tmp); }
  snprintf(buf, buf_size, "T=%s P=%s H=%s", t, p, h);
}

void sensors_telemetry_last(char* buf, uint8_t buf_size) {
  sensors_telemetry(&s_last_data, buf, buf_size);
}

void sensors_print_stats(void) {
  Serial.println(F("--- Датчики климата (SENSORS) ---"));
  if (s_bme_addr) {
    const char* bn = (s_bme_kind == SENS_BME280) ? "BME280" :
                     (s_bme_kind == SENS_BMP280) ? "BMP280" : "BMP180";
    Serial.printf(" Bosch %-8s : addr 0x%02X (OK)\r\n", bn, s_bme_addr);
  }
  if (s_found & (1u << SENS_AHT20)) {
    Serial.printf(" AHT20          : addr 0x%02X (OK)\r\n", s_aht_addr);
  }
  if (hw_cfg.pin_1wire >= 0) {
    Serial.printf(" DS18B20 (GP%d) : %s\r\n", (int)hw_cfg.pin_1wire, s_ds_ok ? "OK" : "не отвечает");
  }
  int16_t rt_t = rtc_temperature_x10();
  if (rt_t != INT16_MIN) {
    Serial.printf(" DS3231 (RTC)   : %s%d.%d C\r\n",
                  (rt_t < 0 ? "-" : "+"), (int)(abs(rt_t) / 10), (int)(abs(rt_t) % 10));
  }
  char tele[48];
  sensors_telemetry_last(tele, sizeof(tele));
  Serial.printf(" Сводка         : %s\r\n", tele);
}

