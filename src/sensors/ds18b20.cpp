// ============================================================================
// src/sensors/ds18b20.cpp — реализация шины 1-Wire и термометра DS18B20
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "ds18b20.h"
#include "../storage/config_parser.h"

extern HwConfig hw_cfg;

static int8_t s_pin = -1;

// ----------------------------------------------------------------------------
// Низкоуровневый протокол 1-Wire на GPIO (RP2040)
// ----------------------------------------------------------------------------
static inline void ow_drive_low(uint8_t pin) {
  gpio_put(pin, 0);
  gpio_set_dir(pin, GPIO_OUT);
}

static inline void ow_release(uint8_t pin) {
  gpio_set_dir(pin, GPIO_IN);
}

static bool ow_reset(uint8_t pin) {
  ow_release(pin);
  busy_wait_us(10);
  uint32_t irq = save_and_disable_interrupts();
  ow_drive_low(pin);
  busy_wait_us(480);
  ow_release(pin);
  busy_wait_us(70);
  bool presence = (gpio_get(pin) == 0);
  restore_interrupts(irq);
  busy_wait_us(410);
  return presence;
}

static void ow_write_bit(uint8_t pin, uint8_t bit) {
  uint32_t irq = save_and_disable_interrupts();
  ow_drive_low(pin);
  if (bit) {
    busy_wait_us(6);
    ow_release(pin);
    restore_interrupts(irq);
    busy_wait_us(64);
  } else {
    busy_wait_us(60);
    ow_release(pin);
    restore_interrupts(irq);
    busy_wait_us(10);
  }
}

static uint8_t ow_read_bit(uint8_t pin) {
  uint32_t irq = save_and_disable_interrupts();
  ow_drive_low(pin);
  busy_wait_us(3);
  ow_release(pin);
  busy_wait_us(10);
  uint8_t bit = gpio_get(pin) ? 1u : 0u;
  restore_interrupts(irq);
  busy_wait_us(52);
  return bit;
}

static void ow_write_byte(uint8_t pin, uint8_t v) {
  for (uint8_t i = 0; i < 8; i++) {
    ow_write_bit(pin, (v >> i) & 1u);
  }
}

static uint8_t ow_read_byte(uint8_t pin) {
  uint8_t v = 0;
  for (uint8_t i = 0; i < 8; i++) {
    if (ow_read_bit(pin)) v |= (uint8_t)(1u << i);
  }
  return v;
}

static uint8_t ow_crc8(const uint8_t* data, uint8_t len) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < len; i++) {
    uint8_t inbyte = data[i];
    for (uint8_t j = 0; j < 8; j++) {
      uint8_t mix = (crc ^ inbyte) & 0x01u;
      crc >>= 1;
      if (mix) crc ^= 0x8Cu;
      inbyte >>= 1;
    }
  }
  return crc;
}

// ----------------------------------------------------------------------------
// Реализация методов SensorDriver для DS18B20
// ----------------------------------------------------------------------------
static bool ds18_init(void) {
  s_pin = hw_cfg.pin_1wire;
  if (s_pin < 0 || s_pin >= 30) {
    s_pin = -1;
    return false;
  }
  gpio_init((uint8_t)s_pin);
  gpio_pull_up((uint8_t)s_pin);
  ow_release((uint8_t)s_pin);
  return ow_reset((uint8_t)s_pin);
}

static bool ds18_start_measure(void) {
  if (s_pin < 0) return false;
  if (!ow_reset((uint8_t)s_pin)) return false;
  ow_write_byte((uint8_t)s_pin, 0xCCu); // Skip ROM
  ow_write_byte((uint8_t)s_pin, 0x44u); // Convert T
  return true;
}

static uint16_t ds18_conv_time_ms(void) {
  return 760u; // 12-битное разрешение DS18B20 (макс. 750 мс)
}

static bool ds18_read_result(SensorReading* out) {
  if (!out || s_pin < 0) return false;
  if (!ow_reset((uint8_t)s_pin)) return false;
  ow_write_byte((uint8_t)s_pin, 0xCCu); // Skip ROM
  ow_write_byte((uint8_t)s_pin, 0xBEu); // Read Scratchpad

  uint8_t sp[9];
  for (uint8_t i = 0; i < 9; i++) sp[i] = ow_read_byte((uint8_t)s_pin);
  if (ow_crc8(sp, 8) != sp[8]) return false;

  int16_t raw = (int16_t)(((uint16_t)sp[1] << 8) | sp[0]);
  int32_t scaled = (int32_t)raw * 10;
  out->valid        = true;
  out->temp_x10     = (int16_t)((scaled >= 0 ? (scaled + 8) : (scaled - 8)) / 16);
  out->humidity_x10 = UINT16_MAX;
  out->pressure_pa  = INT32_MIN;
  return true;
}

static const SensorDriver s_ds18b20_drv = {
  "DS18B20",
  ds18_init,
  ds18_start_measure,
  ds18_conv_time_ms,
  ds18_read_result
};

const SensorDriver* sensor_ds18b20(void) {
  return &s_ds18b20_drv;
}

