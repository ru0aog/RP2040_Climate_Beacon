// ============================================================================
// src/sensors/sensors.cpp — реализация диспетчера опроса датчиков климата
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "sensors.h"
#include "ds18b20.h"
#include "../beacon_state.h"
#include "../power.h"
#include "../rtc.h"
#include "../storage/config_parser.h"
#include "../storage/log_ring.h"
#include "../diagnostics.h"

extern BeaconRuntime rt;
extern HwConfig      hw_cfg;

enum SensPollState : uint8_t {
  SENS_IDLE = 0,
  SENS_WAIT_CONV
};

static SensPollState       s_state         = SENS_IDLE;
static const SensorDriver* s_active_drv    = nullptr;
static SensorReading       s_last_reading  = { false, INT16_MIN, UINT16_MAX, INT32_MIN };
static uint32_t            s_conv_start_ms = 0;
static uint16_t            s_conv_wait_ms  = 0;
static uint32_t            s_next_poll_ms  = 0;

void sensors_init(void) {
  s_state        = SENS_IDLE;
  s_active_drv   = nullptr;
  s_last_reading = { false, INT16_MIN, UINT16_MAX, INT32_MIN };
  s_next_poll_ms = millis() + 500UL;

  const SensorDriver* drv = sensor_ds18b20();
  if (hw_cfg.pin_1wire >= 0) {
    power_set_bm(true);
    delay(5);
    if (drv && drv->init && drv->init()) {
      s_active_drv = drv;
      Serial.printf("[SENS] %s обнаружен на GP%d\r\n", drv->name, (int)hw_cfg.pin_1wire);
      if (drv->start_measure && drv->start_measure()) {
        s_state         = SENS_WAIT_CONV;
        s_conv_start_ms = millis();
        s_conv_wait_ms  = drv->conv_time_ms ? drv->conv_time_ms() : 760u;
      }
    } else {
      Serial.printf("[SENS] GP%d: датчик %s не ответил\r\n", (int)hw_cfg.pin_1wire, drv->name);
      power_set_bm(false);
    }
  }

  int16_t rtc_t = rtc_temperature_x10();
  rt.sensors_ready = (s_active_drv != nullptr) || (rtc_t != INT16_MIN);
}

void sensors_poll(void) {
  if (rt.is_transmitting) return;

  uint32_t now = millis();
  if (s_active_drv) {
    if (s_state == SENS_WAIT_CONV) {
      if ((uint32_t)(now - s_conv_start_ms) >= s_conv_wait_ms) {
        SensorReading r = { false, INT16_MIN, UINT16_MAX, INT32_MIN };
        if (s_active_drv->read_result && s_active_drv->read_result(&r) && r.valid) {
          s_last_reading   = r;
          rt.sensors_ready = true;
        } else {
          s_last_reading.valid = false;
        }
        s_state = SENS_IDLE;
        power_set_bm(false);
        s_next_poll_ms = now + 30000UL;
      }
      return;
    }

    if ((int32_t)(now - s_next_poll_ms) >= 0) {
      power_set_bm(true);
      if (s_active_drv->start_measure && s_active_drv->start_measure()) {
        s_state         = SENS_WAIT_CONV;
        s_conv_start_ms = now;
        s_conv_wait_ms  = s_active_drv->conv_time_ms ? s_active_drv->conv_time_ms() : 760u;
      } else {
        s_last_reading.valid = false;
        power_set_bm(false);
        s_next_poll_ms = now + 30000UL;
      }
    }
  } else if ((int32_t)(now - s_next_poll_ms) >= 0) {
    if (rtc_temperature_x10() != INT16_MIN) rt.sensors_ready = true;
    s_next_poll_ms = now + 30000UL;
  }
}

void sensors_measure_now(void) {
  if (s_active_drv && !rt.is_transmitting) {
    power_set_bm(true);
    delay(2);
    if (s_active_drv->start_measure && s_active_drv->start_measure()) {
      uint16_t w = s_active_drv->conv_time_ms ? s_active_drv->conv_time_ms() : 760u;
      delay(w);
      SensorReading r = { false, INT16_MIN, UINT16_MAX, INT32_MIN };
      if (s_active_drv->read_result && s_active_drv->read_result(&r) && r.valid) {
        s_last_reading   = r;
        rt.sensors_ready = true;
      }
    }
    power_set_bm(false);
    s_state = SENS_IDLE;
    s_next_poll_ms = millis() + 30000UL;
  }
  int16_t t = sensors_temp_x10();
  if (t != INT16_MIN) {
    log_ring_append_ev(EV_SELFTEST_OK, 0, (uint32_t)(int32_t)t);
  }
}

int16_t sensors_temp_x10(void) {
  if (s_active_drv && s_last_reading.valid && s_last_reading.temp_x10 != INT16_MIN) {
    return s_last_reading.temp_x10;
  }
  return rtc_temperature_x10();
}

bool sensors_ds18b20_ok(void) {
  return (s_active_drv != nullptr) && s_last_reading.valid && (s_last_reading.temp_x10 != INT16_MIN);
}

void sensors_print_stats(void) {
  Serial.println(F("--- Датчики климата (SENSORS) ---"));
  if (hw_cfg.pin_1wire >= 0) {
    if (sensors_ds18b20_ok()) {
      int16_t t = s_last_reading.temp_x10;
      Serial.printf(" DS18B20 (GP%d) : %s%d.%d C (OK)\r\n",
                    (int)hw_cfg.pin_1wire, (t < 0 ? "-" : "+"),
                    (int)(abs(t) / 10), (int)(abs(t) % 10));
    } else {
      Serial.printf(" DS18B20 (GP%d) : не отвечает / CRC error\r\n", (int)hw_cfg.pin_1wire);
    }
  } else {
    Serial.println(F(" DS18B20        : отключён ([PIN_1WIRE]=-1)"));
  }
  int16_t rt_t = rtc_temperature_x10();
  if (rt_t != INT16_MIN) {
    Serial.printf(" DS3231 (RTC)   : %s%d.%d C\r\n",
                  (rt_t < 0 ? "-" : "+"), (int)(abs(rt_t) / 10), (int)(abs(rt_t) % 10));
  } else {
    Serial.println(F(" DS3231 (RTC)   : недоступен"));
  }
}

