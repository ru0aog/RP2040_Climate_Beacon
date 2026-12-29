// ============================================================================
// src/modes/olivia.cpp — мода Olivia 8/250 (Walsh 64, scramble 0xE257E6D0291574EC,
// nShift 13, 8 тонов, 31.25 Гц, 32 мс/тон). Неблокирующий Mode-контракт.
// Порт из olivia_modem.cpp (RP2040_beacon).
// ============================================================================

#include "mode_iface.h"
#include "olivia.h"
#include "mfsk_engine.h"
#include "../vfo/vfo_iface.h"
#include "../vfo/vfo.h"
#include "../diagnostics.h"
#include "../beacon_state.h"
#include "../disp/disp.h"
#include "../led.h"
#include "../ui/gui_status.h"

// ----------------------------------------------------------------------------
// Параметры Olivia 8/250
// ----------------------------------------------------------------------------
#define OLIVIA_TONES      8
#define OLIVIA_BITS       3
#define OLIVIA_SYMBOL_US  32000UL
#define OLIVIA_STEP_MHZ   31250ULL    // 31.25 Гц
#define OLIVIA_MAX_MSG    128         // 128 × 64 = 8192 тонов (8 КБ)

#define OLIVIA_SPB        64u
#define OLIVIA_SCRAMBLE   0xE257E6D0291574ECULL
#define OLIVIA_NSHIFT     13u
#define OLIVIA_WRAP       (OLIVIA_SPB - 1u)

static uint8_t s_olivia_tones = 8;
static uint8_t s_olivia_bits  = 3;

static ModeDesc s_desc = {
  .id              = MODE_OLIVIA,
  .ntones          = OLIVIA_TONES,
  .step_mHz        = OLIVIA_STEP_MHZ,
  .symbol_us       = OLIVIA_SYMBOL_US,
  .narrowband      = false,         // MASH нужен: step даёт разнос тонов
  .max_msg_len     = OLIVIA_MAX_MSG,
  .base_offset_mHz = -109375,       // -3.5 * 31.25 Гц — центр полосы
};

void olivia_set_submode(uint32_t submode) {
  uint16_t t = (uint16_t)(submode / 10000UL);
  uint16_t bw = (uint16_t)(submode % 10000UL);
  uint8_t bits = 3;
  if      (t == 4)  bits = 2;
  else if (t == 8)  bits = 3;
  else if (t == 16) bits = 4;
  else if (t == 32) bits = 5;
  else { t = 8; bw = 250; bits = 3; }

  if (bw != 125 && bw != 250 && bw != 500 && bw != 1000 && bw != 2000) bw = 250;

  s_olivia_tones = (uint8_t)t;
  s_olivia_bits  = bits;
  s_desc.ntones  = (uint8_t)t;
  s_desc.step_mHz = ((uint64_t)bw * 1000ULL) / t;
  s_desc.symbol_us = (uint32_t)(1000000000ULL / s_desc.step_mHz);
  s_desc.base_offset_mHz = -((int64_t)(t - 1) * (int64_t)s_desc.step_mHz) / 2;
}

static const ModeDesc* olivia_desc(void) { return &s_desc; }

// ----------------------------------------------------------------------------
// Состояние сеанса (в общем буфере g_mode_scratch)
// ----------------------------------------------------------------------------
#define s_tones   ((uint8_t*)(g_mode_scratch + 0))
#define s_tone_ci ((uint8_t*)(g_mode_scratch + (OLIVIA_MAX_MSG * OLIVIA_SPB)))
static uint16_t s_total;
static uint16_t s_pos;
static uint64_t s_t0;
static bool     s_finished;
static uint16_t s_msg_cp[OLIVIA_MAX_MSG + 1];
static uint8_t  s_printed_ci;

// ----------------------------------------------------------------------------
// Walsh-Адамар 64×64
// ----------------------------------------------------------------------------
static uint64_t walsh64[64];
static bool     walsh_ready = false;

static void build_walsh64(void) {
  for (int i = 0; i < 64; i++) {
    uint64_t row = 0;
    uint8_t pi = __builtin_parity((unsigned)i);
    for (int j = 0; j < 64; j++) {
      if (__builtin_parity((unsigned)(i & j)) ^ pi)
        row |= (1ULL << (63 - j));
    }
    walsh64[i] = row;
  }
  walsh_ready = true;
}

static inline uint8_t to_gray(uint8_t v) { return v ^ (v >> 1); }

// ----------------------------------------------------------------------------
// Кодирование: текст -> тоны (Olivia flush_block, неблокирующий)
// ----------------------------------------------------------------------------
static uint16_t olivia_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {
  (void)tones; (void)buf_size;
  if (!walsh_ready) build_walsh64();
  s_total = 0;
  s_msg_cp[0] = 0;

  char block[6];
  uint8_t block_ci[6] = {0};
  uint8_t bc = 0;
  const uint8_t nbits = s_olivia_bits;
  const uint8_t ntones = s_olivia_tones;

  auto flush_block = [&]() -> bool {
    if (bc == 0) return true;
    for (uint8_t p = bc; p < nbits; p++) { block[p] = 0; block_ci[p] = 0; }

    uint8_t out[OLIVIA_SPB];
    for (int t = 0; t < OLIVIA_SPB; t++) out[t] = 0;

    for (uint8_t freqBit = 0; freqBit < nbits; freqBit++) {
      uint16_t v = (uint8_t)block[freqBit] & 0x7Fu;
      uint16_t idx = v & OLIVIA_WRAP;
      uint8_t  inv = (v >= OLIVIA_SPB) ? 1 : 0;
      uint64_t row = walsh64[idx];
      if (inv) row = ~row;

      uint8_t codeBit = (uint8_t)((freqBit * OLIVIA_NSHIFT) & OLIVIA_WRAP);
      for (int t = 0; t < OLIVIA_SPB; t++) {
        uint8_t neg = (uint8_t)((row >> (OLIVIA_WRAP - t)) & 1ULL);
        neg ^= (uint8_t)((OLIVIA_SCRAMBLE >> codeBit) & 1ULL);
        if (neg) {
          uint8_t bit = freqBit + (uint8_t)(t % nbits);
          if (bit >= nbits) bit -= nbits;
          out[t] |= (uint8_t)(1u << bit);
        }
        codeBit = (uint8_t)((codeBit + 1) & OLIVIA_WRAP);
      }
    }

    for (int t = 0; t < OLIVIA_SPB; t++) {
      uint8_t tone = to_gray(out[t]) & (ntones - 1);
      if (s_total >= OLIVIA_MAX_MSG * OLIVIA_SPB) return false;
      uint8_t slot_b = (uint8_t)((t * nbits) / OLIVIA_SPB);
      s_tone_ci[s_total] = block_ci[slot_b];
      s_tones[s_total++] = tone;
    }
    bc = 0;
    return true;
  };

  // Преамбула — 6 блоков NUL
  for (int i = 0; i < nbits * 6; i++) {
    block[bc++] = 0;
    if (bc >= nbits) { if (!flush_block()) return 0; }
  }
  // Полезная нагрузка
  uint8_t cp_cnt = 1;
  for (const char* p = msg; *p; ) {
    uint8_t b1 = (uint8_t)*p++;
    uint16_t ucp = b1;
    if ((b1 == 0xD0 || b1 == 0xD1) && *p) {
      uint8_t b2 = (uint8_t)*p++;
      ucp = ((uint16_t)(b1 & 0x1F) << 6) | (b2 & 0x3F);
      uint8_t ci = (cp_cnt <= OLIVIA_MAX_MSG) ? cp_cnt++ : 0;
      if (ci) s_msg_cp[ci] = ucp;
      block_ci[bc] = ci; block[bc++] = (char)b1;
      if (bc >= nbits) { if (!flush_block()) return 0; }
      block_ci[bc] = ci; block[bc++] = (char)b2;
      if (bc >= nbits) { if (!flush_block()) return 0; }
    } else {
      uint8_t ci = (cp_cnt <= OLIVIA_MAX_MSG) ? cp_cnt++ : 0;
      if (ci) s_msg_cp[ci] = ucp;
      block_ci[bc] = ci; block[bc++] = (char)b1;
      if (bc >= nbits) { if (!flush_block()) return 0; }
    }
  }
  if (bc > 0) { if (!flush_block()) return 0; }
  // Постамбула — 2 блока NUL
  for (int i = 0; i < nbits * 2; i++) {
    block[bc++] = 0;
    if (bc >= nbits) { if (!flush_block()) return 0; }
  }

  return s_total;
}

// ----------------------------------------------------------------------------
// Сервис: выдать тон по абсолютному расписанию
// ----------------------------------------------------------------------------
static bool olivia_service(void) {
  if (s_finished) return true;

  uint64_t now = time_us_64();
  uint64_t t_slot = s_t0 + (uint64_t)s_pos * s_desc.symbol_us;

  if (now < t_slot) return true;

  // Все тоны переданы, последний интервал выдержан.
  if (s_pos >= s_total) {
    s_finished = true;
    vfo_key(false);
    led_tx(false);
    if (Serial) Serial.println('"');
    return true;
  }

  if (!vfo_tone(s_tones[s_pos])) {
    diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);
    s_finished = true;
    vfo_key(false);
    led_tx(false);
    return false;
  }

  uint8_t ci = s_tone_ci[s_pos];
  uint16_t cp = (ci > s_printed_ci) ? s_msg_cp[ci] : 0;
  if (ci > s_printed_ci) {
    s_printed_ci = ci;
    if (cp) disp_put_cp(cp);
  }
  disp_tx_slot_us(s_desc.symbol_us);
  gui_status_set_char(cp, s_pos, s_total);
  led_tx(true);
  s_pos++;

  return true;
}

static void olivia_start(uint64_t t0_us) {
  s_t0 = t0_us;
  s_pos = 0;
  s_printed_ci = 0;
  s_finished = (s_total == 0);

  if (s_finished) {
    vfo_key(false);
    led_tx(false);
    return;
  }

  vfo_key(true);

  if (!vfo_tone(s_tones[0])) {
    diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);
    s_finished = true;
    vfo_key(false);
    led_tx(false);
    return;
  }

  gui_status_set_char(0, 0, s_total);
  s_pos = 1;
  led_tx(true);
}

static void olivia_abort(void) {
  s_finished = true;
  vfo_key(false);
  led_tx(false);
  if (Serial) Serial.println(F("\" (abort)"));
}


static bool olivia_is_finished(void) { return s_finished; }

bool olivia_load_message(const char* msg) {
  if (!msg || !*msg) return false;
  return olivia_encode(msg, nullptr, 0) > 0;
}

static const Mode s_olivia = {
  .desc        = olivia_desc,
  .encode      = olivia_encode,
  .start       = olivia_start,
  .service     = olivia_service,
  .abort       = olivia_abort,
  .is_finished = olivia_is_finished,
};

const Mode* mode_olivia(void) { return &s_olivia; }

