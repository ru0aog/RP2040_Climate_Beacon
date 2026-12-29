// ============================================================================
// src/modes/psk31.cpp — мода BPSK31 / BPSK63 (фазовая манипуляция 180° на Si5351)
// На Si5351 переключение фазы на 180° выполняется без разрыва несущей установкой
// бита CLKx_INV (0x10) в регистре управления выходом (16 + si5351_clk_out).
// ============================================================================

#include "mode_iface.h"
#include "psk31.h"
#include "../vfo/vfo_iface.h"
#include "../vfo/vfo.h"
#include "../diagnostics.h"
#include "../beacon_state.h"
#include "../disp/disp.h"
#include "../led.h"
#include "../ui/gui_status.h"
#include "../storage/config_parser.h"
#include "../board_init.h"
#include "../watchdog.h"
#include <Wire.h>
#include <string.h>
#include <hardware/gpio.h>
#include <hardware/clocks.h>
#include <hardware/structs/clocks.h>

#define PSK31_MAX_MSG   128
#define PSK31_MAX_BITS  2048

static uint32_t s_bit_us   = 32000UL; // 31.25 бод = 32000 мкс
static uint16_t s_dcd_bits = 32u;     // преамбула/постоамбула по стандарту Fldigi psk.cxx

static ModeDesc s_desc = {
  .id              = MODE_PSK31,
  .ntones          = 1,
  .step_mHz        = 0,
  .symbol_us       = 32000UL,
  .narrowband      = false,
  .max_msg_len     = PSK31_MAX_MSG,
  .base_offset_mHz = 0,
};

static const ModeDesc* psk31_desc(void) { return &s_desc; }

void psk31_set_submode(uint32_t submode) {
  switch (submode) {
    case 63u:   s_bit_us = 16000UL; s_dcd_bits = 64u;  break;
    case 125u:  s_bit_us = 8000UL;  s_dcd_bits = 128u; break;
    case 250u:  s_bit_us = 4000UL;  s_dcd_bits = 256u; break;
    case 500u:  s_bit_us = 2000UL;  s_dcd_bits = 512u; break;
    case 1000u: s_bit_us = 1000UL;  s_dcd_bits = 128u; break;
    default:    s_bit_us = 32000UL; s_dcd_bits = 32u;  break;
  }
  s_desc.symbol_us = s_bit_us;
}

// Эталонная таблица PSK31 Varicode из Fldigi (varicode.cxx, ASCII 0..127, разделитель '00')
static const char* const kPskVaricode[128] = {
  "1010101011","1011011011","1011101101","1101110111","1011101011","1101011111","1011101111","1011111101",
  "1011111111","11101111","11101","1101101111","1011011101","11111","1101110101","1110101011",
  "1011110111","1011110101","1110101101","1110101111","1101011011","1101101011","1101101101","1101010111",
  "1101111011","1101111101","1110110111","1101010101","1101011101","1110111011","1011111011","1101111111",
  "1","111111111","101011111","111110101","111011011","1011010101","1010111011","101111111",
  "11111011","11110111","101101111","111011111","1110101","110101","1010111","110101111",
  "10110111","10111101","11101101","11111111","101110111","101011011","101101011","110101101",
  "110101011","110110111","11110101","110111101","111101101","1010101","111010111","1010101111",
  "1010111101","1111101","11101011","10101101","10110101","1110111","11011011","11111101",
  "101010101","1111111","111111101","101111101","11010111","10111011","11011101","10101011",
  "11010101","111011101","10101111","1101111","1101101","101010111","110110101","101011101",
  "101110101","101111011","1010101101","111110111","111101111","111111011","1010111111","101101101",
  "1011011111","1011","1011111","101111","101101","11","111101","1011011",
  "101011","1101","111101011","10111111","11011","111011","1111","111",
  "111111","110111111","10101","10111","101","110111","1111011","1101011",
  "11011111","1011101","111010101","1010110111","110111011","1010110101","1011010111","1110110101"
};

#define s_bits     ((uint8_t*)(g_mode_scratch + 0))
#define s_bit_echo ((char*)(g_mode_scratch + PSK31_MAX_BITS))

static uint16_t s_total     = 0;
static uint16_t s_pos       = 0;
static uint64_t s_t_next    = 0;
static bool     s_finished  = true;
static bool     s_phase_inv = false;

static void psk31_set_i2c_fast(bool fast) {
  if (vfo_active_backend() == VFO_BACKEND_SI5351 && device_SI[0] == 1) {
    TwoWire* w = (device_SI[1] == 0) ? &Wire : &Wire1;
    w->setClock(fast ? 400000UL : 100000UL);
  }
}

static void psk31_apply_phase(bool inv) {
  s_phase_inv = inv;
  uint8_t be = vfo_active_backend();
  if (be == VFO_BACKEND_SI5351 && device_SI[0] == 1) {
    TwoWire* w = (device_SI[1] == 0) ? &Wire : &Wire1;
    uint8_t addr = device_SI[4];
    uint8_t reg  = (uint8_t)(16u + (hw_cfg.si5351_clk_out & 0x03u));
    uint8_t val  = (uint8_t)(0x4Fu | (s_phase_inv ? 0x10u : 0x00u));
    w->beginTransmission(addr);
    w->write(reg);
    w->write(val);
    w->endTransmission();
  } else if (be == VFO_BACKEND_DDS && hw_cfg.pin_freq_out >= 0) {
    gpio_set_outover((uint)hw_cfg.pin_freq_out, s_phase_inv ? GPIO_OVERRIDE_INVERT : GPIO_OVERRIDE_NORMAL);
  }
}

static void psk31_flip_phase(void) {
  psk31_apply_phase(!s_phase_inv);
}

static uint16_t psk31_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {
  (void)tones; (void)buf_size;
  uint16_t n = 0;
  for (uint16_t i = 0; i < PSK31_MAX_BITS; i++) s_bit_echo[i] = 0;

  // Преамбула: реверсы фазы 180° для захвата АПЧ (32..512 бит по стандарту Fldigi)
  for (uint16_t i = 0; i < s_dcd_bits && n < PSK31_MAX_BITS; i++) s_bits[n++] = 0;

  for (const char* p = msg; *p; p++) {
    uint8_t c = (uint8_t)*p;
    if (c >= 128) c = '?';
    const char* code = kPskVaricode[c];
    if (n < PSK31_MAX_BITS) s_bit_echo[n] = (char)c;
    while (*code && n < PSK31_MAX_BITS) {
      s_bits[n++] = (uint8_t)(*code++ - '0');
    }
    // Межсимвольный разделитель "00"
    if (n + 2 <= PSK31_MAX_BITS) { s_bits[n++] = 0; s_bits[n++] = 0; }
  }

  // Постамбула: чистая несущая без переворотов фазы (32..512 бит по стандарту Fldigi)
  for (uint16_t i = 0; i < s_dcd_bits && n < PSK31_MAX_BITS; i++) s_bits[n++] = 1;
  return n;
}

static void psk31_start(uint64_t t0_us) {
  s_t_next = t0_us;
  s_pos = 0;
  psk31_set_i2c_fast(true);
  psk31_apply_phase(false);
  s_finished = (s_total == 0);
}

static bool psk31_service(void) {
  if (s_finished) return true;

  // На скоростях >= 125 бод (s_bit_us < 16000 мкс) удерживаем жёсткий микросекундный
  // цикл без выхода в loop(), чтобы USB/CDC и периферия не вносили джиттер
  if (s_bit_us < 16000UL) {
    while (s_pos < s_total) {
      while (time_us_64() < s_t_next) {
        tight_loop_contents();
      }
      if (s_bits[s_pos] == 0) psk31_flip_phase();
      led_tx(!s_phase_inv);
      s_t_next += s_bit_us;
      s_pos++;
      if ((s_pos & 31u) == 0) wd_report(WD_CH_MAIN_LOOP);
    }
    while (time_us_64() < s_t_next) {
      tight_loop_contents();
    }
    s_finished = true;
    psk31_apply_phase(false);
    psk31_set_i2c_fast(false);
    vfo_key(false);
    led_tx(false);
    return true;
  }

  uint64_t now = time_us_64();
  if (now < s_t_next) return true;

  if (s_pos >= s_total) {
    s_finished = true;
    psk31_apply_phase(false);
    psk31_set_i2c_fast(false);
    vfo_key(false);
    led_tx(false);
    return true;
  }

  char ec = s_bit_echo[s_pos];
  if (ec) {
    disp_putc(ec);
    gui_status_set_char((uint8_t)ec, s_pos, s_total);
  }
  if (s_bits[s_pos] == 0) psk31_flip_phase();
  led_tx(!s_phase_inv);
  s_t_next += s_bit_us;
  s_pos++;
  return true;
}

static void psk31_abort(void) {
  s_finished = true;
  psk31_apply_phase(false);
  psk31_set_i2c_fast(false);
  vfo_key(false);
  led_tx(false);
}
static bool psk31_is_finished(void) { return s_finished; }

bool psk31_load_message(const char* msg) {
  if (!msg || !*msg) return false;
  s_total = psk31_encode(msg, nullptr, 0);
  return s_total > 0;
}

static const Mode s_psk31 = {
  .desc = psk31_desc, .encode = psk31_encode, .start = psk31_start,
  .service = psk31_service, .abort = psk31_abort, .is_finished = psk31_is_finished,
};

const Mode* mode_psk31(void) { return &s_psk31; }

