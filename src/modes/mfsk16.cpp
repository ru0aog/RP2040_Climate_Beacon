// ============================================================================
// src/modes/mfsk16.cpp — мода MFSK16 (16 тонов, 15.625 Гц, 64 мс, FEC K=7,
// перемежитель 4×10, Gray, преамбула 107 + preamble/3, CR STX CR, CR EOT CR,
// flush). Неблокирующий Mode-контракт. Порт из thor_modem.cpp (RP2040_beacon).
// ============================================================================

#include "mode_iface.h"
#include "mfsk16.h"
#include "mfsk_engine.h"
#include "../vfo/vfo_iface.h"
#include "../vfo/vfo.h"
#include "../diagnostics.h"
#include "../beacon_state.h"
#include "../disp/disp.h"
#include "../led.h"
#include "../ui/gui_status.h"
#include "../watchdog.h"

// ----------------------------------------------------------------------------
// Параметры семейства MFSK (MFSK-4 / 8 / 11 / 16 / 22 / 31 / 32 / 64 / 128)
// ----------------------------------------------------------------------------
#define MFSK16_MAX_MSG       96
#define MFSK16_MAX_TONES_BUF 2048         // 2048 * 2 = 4096 Б = g_mode_scratch

#define MFSK16_K             7
#define MFSK16_POLY1         0x6d
#define MFSK16_POLY2         0x4f
#define MFSK16_MAX_IL_SIZE   5            // до 5 бит/символ (MFSK-4/8, 32 тона)
#define MFSK16_MAX_IL_DEPTH  20           // до 20 (MFSK-128)

static uint8_t  s_numtones  = 16;
static uint8_t  s_symbits   = 4;
static uint8_t  s_il_depth  = 10;
static uint16_t s_preamble  = 107;
static uint32_t s_symbol_us = 64000UL;

static ModeDesc s_desc = {
  .id              = MODE_MFSK16,
  .ntones          = 16,
  .step_mHz        = 15625ULL,
  .symbol_us       = 64000UL,
  .narrowband      = false,
  .max_msg_len     = MFSK16_MAX_MSG,
  .base_offset_mHz = -117187LL,
};

static const ModeDesc* mfsk16_desc(void) { return &s_desc; }

void mfsk16_set_submode(uint32_t submode) {
  switch (submode) {
    case 4:
      s_numtones = 32; s_symbits = 5; s_il_depth = 5; s_preamble = 107; s_symbol_us = 256000UL;
      s_desc.ntones = 32; s_desc.step_mHz = 3906ULL;   s_desc.symbol_us = 256000UL;
      s_desc.narrowband = true;  s_desc.base_offset_mHz = -60547LL;
      break;
    case 8:
      s_numtones = 32; s_symbits = 5; s_il_depth = 5; s_preamble = 107; s_symbol_us = 128000UL;
      s_desc.ntones = 32; s_desc.step_mHz = 7813ULL;   s_desc.symbol_us = 128000UL;
      s_desc.narrowband = true;  s_desc.base_offset_mHz = -121094LL;
      break;
    case 11:
      s_numtones = 16; s_symbits = 4; s_il_depth = 10; s_preamble = 107; s_symbol_us = 92880UL;
      s_desc.ntones = 16; s_desc.step_mHz = 10767ULL;  s_desc.symbol_us = 92880UL;
      s_desc.narrowband = true;  s_desc.base_offset_mHz = -80750LL;
      break;
    case 22:
      s_numtones = 16; s_symbits = 4; s_il_depth = 10; s_preamble = 107; s_symbol_us = 46440UL;
      s_desc.ntones = 16; s_desc.step_mHz = 21533ULL;  s_desc.symbol_us = 46440UL;
      s_desc.narrowband = false; s_desc.base_offset_mHz = -161499LL;
      break;
    case 31:
      s_numtones = 8;  s_symbits = 3; s_il_depth = 10; s_preamble = 107; s_symbol_us = 32000UL;
      s_desc.ntones = 8;  s_desc.step_mHz = 31250ULL;  s_desc.symbol_us = 32000UL;
      s_desc.narrowband = false; s_desc.base_offset_mHz = -109375LL;
      break;
    case 32:
      s_numtones = 16; s_symbits = 4; s_il_depth = 10; s_preamble = 107; s_symbol_us = 32000UL;
      s_desc.ntones = 16; s_desc.step_mHz = 31250ULL;  s_desc.symbol_us = 32000UL;
      s_desc.narrowband = false; s_desc.base_offset_mHz = -234375LL;
      break;
    case 64:
      s_numtones = 16; s_symbits = 4; s_il_depth = 10; s_preamble = 180; s_symbol_us = 16000UL;
      s_desc.ntones = 16; s_desc.step_mHz = 62500ULL;  s_desc.symbol_us = 16000UL;
      s_desc.narrowband = false; s_desc.base_offset_mHz = -468750LL;
      break;
    case 128:
      s_numtones = 16; s_symbits = 4; s_il_depth = 20; s_preamble = 214; s_symbol_us = 8000UL;
      s_desc.ntones = 16; s_desc.step_mHz = 125000ULL; s_desc.symbol_us = 8000UL;
      s_desc.narrowband = false; s_desc.base_offset_mHz = -937500LL;
      break;
    case 16:
    default:
      s_numtones = 16; s_symbits = 4; s_il_depth = 10; s_preamble = 107; s_symbol_us = 64000UL;
      s_desc.ntones = 16; s_desc.step_mHz = 15625ULL;  s_desc.symbol_us = 64000UL;
      s_desc.narrowband = false; s_desc.base_offset_mHz = -117187LL;
      break;
  }
}

// ----------------------------------------------------------------------------
// Состояние сеанса (в общем буфере g_mode_scratch)
// ----------------------------------------------------------------------------
#define s_tones   ((uint8_t*)(g_mode_scratch + 0))
#define s_tone_ci ((uint8_t*)(g_mode_scratch + MFSK16_MAX_TONES_BUF))
static uint16_t s_total;
static uint16_t s_pos;
static uint64_t s_t0;
static bool     s_finished;
static uint16_t s_msg_cp[MFSK16_MAX_MSG + 1];
static uint8_t  s_cur_ci;
static uint8_t  s_printed_ci;

// ----------------------------------------------------------------------------
// FEC: свёрточный код K=7 (0x6d, 0x4f) + перемежитель symbits × depth
// ----------------------------------------------------------------------------
static uint32_t enc_shreg = 0;
static uint8_t  il_table[MFSK16_MAX_IL_DEPTH * MFSK16_MAX_IL_SIZE * MFSK16_MAX_IL_SIZE];
static uint32_t fec_bitshreg = 0;
static int      fec_bitstate = 0;

static inline uint8_t mfsk16_grayencode(uint8_t data) {
  uint8_t bits = data;
  for (int i = 1; i < 8; i++) bits ^= (uint8_t)(data >> i);
  return bits;
}

static inline uint8_t* il_tab(int i, int j, int k) {
  return &il_table[(s_symbits * s_symbits * i) + (s_symbits * j) + k];
}

static void il_symbols(uint8_t* psyms) {
  for (int k = 0; k < s_il_depth; k++) {
    for (int i = 0; i < s_symbits; i++)
      for (int j = 0; j < s_symbits - 1; j++)
        *il_tab(k, i, j) = *il_tab(k, i, j + 1);
    for (int i = 0; i < s_symbits; i++)
      *il_tab(k, i, s_symbits - 1) = psyms[i];
    for (int i = 0; i < s_symbits; i++)
      psyms[i] = *il_tab(k, i, s_symbits - i - 1);
  }
}

static void il_bits(uint32_t* pbits) {
  uint8_t syms[MFSK16_MAX_IL_SIZE];
  for (int i = 0; i < s_symbits; i++)
    syms[i] = (uint8_t)((*pbits >> (s_symbits - i - 1)) & 1u);
  il_symbols(syms);
  uint32_t v = 0;
  for (int i = 0; i < s_symbits; i++) v = (v << 1) | syms[i];
  *pbits = v;
}

static void fec_reset() {
  enc_shreg = 0;
  memset(il_table, 0, sizeof(il_table));
  fec_bitshreg = 0;
  fec_bitstate = 0;
}

static inline uint8_t mfsk16_encode_bit(uint8_t bit) {
  enc_shreg = (enc_shreg << 1) | (bit & 1u);
  uint8_t o0 = (uint8_t)__builtin_parity(enc_shreg & MFSK16_POLY1);
  uint8_t o1 = (uint8_t)__builtin_parity(enc_shreg & MFSK16_POLY2);
  return (uint8_t)(o0 | (o1 << 1));
}

static bool fec_send_bit(uint8_t bit, uint8_t* out, uint16_t* n) {
  uint8_t data = mfsk16_encode_bit(bit);
  uint8_t mask = (uint8_t)((1u << s_symbits) - 1u);
  for (int i = 0; i < 2; i++) {
    fec_bitshreg = (fec_bitshreg << 1) | ((data >> i) & 1u);
    fec_bitstate++;
    if (fec_bitstate == s_symbits) {
      il_bits(&fec_bitshreg);
      if (*n < MFSK16_MAX_TONES_BUF) {
        s_tone_ci[*n] = s_cur_ci;
        out[(*n)++] = (uint8_t)(fec_bitshreg & mask);
      }
      fec_bitstate = 0;
      fec_bitshreg = 0;
    }
  }
  return true;
}

static bool fec_send_code(const char* code, uint8_t* out, uint16_t* n) {
  while (*code) if (!fec_send_bit((uint8_t)(*code++ - '0'), out, n)) return false;
  return true;
}

// ----------------------------------------------------------------------------
// Кодирование: текст -> тоны (FEC + перемежитель + Gray + преамбула)
// ----------------------------------------------------------------------------
static uint16_t mfsk16_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {
  (void)tones; (void)buf_size;
  s_total = 0;
  fec_reset();
  s_msg_cp[0] = 0;
  s_cur_ci = 0;

  uint16_t n = 0;

  // Преамбула: preamble нулевых бит (clearbits) + preamble/3 нулевых бит (в эфир)
  for (int i = 0; i < s_preamble; i++) {
    uint8_t data = mfsk16_encode_bit(0);
    for (int k = 0; k < 2; k++) {
      fec_bitshreg = (fec_bitshreg << 1) | ((data >> k) & 1u);
      fec_bitstate++;
      if (fec_bitstate == s_symbits) {
        il_bits(&fec_bitshreg);
        fec_bitstate = 0;
        fec_bitshreg = 0;
      }
    }
  }
  for (int i = 0; i < s_preamble / 3; i++) {
    if (!fec_send_bit(0, s_tones, &n)) return 0;
  }

  // START: CR STX CR
  if (!fec_send_code(mfsk_varicode['\r'], s_tones, &n)) return 0;
  if (!fec_send_code(mfsk_varicode[2],   s_tones, &n)) return 0;   // STX
  if (!fec_send_code(mfsk_varicode['\r'], s_tones, &n)) return 0;

  // Полезная нагрузка: для каждого символа — varicode
  uint8_t cp_cnt = 1;
  for (const char* p = msg; *p; ) {
    uint8_t b1 = (uint8_t)*p++;
    uint16_t ucp = b1;
    if ((b1 == 0xD0 || b1 == 0xD1) && *p) {
      uint8_t b2 = (uint8_t)*p++;
      ucp = ((uint16_t)(b1 & 0x1F) << 6) | (b2 & 0x3F);
      if (cp_cnt <= MFSK16_MAX_MSG) {
        s_msg_cp[cp_cnt] = ucp;
        s_cur_ci = cp_cnt++;
      }
      if (!fec_send_code(mfsk_varicode[b1], s_tones, &n)) return 0;
      if (!fec_send_code(mfsk_varicode[b2], s_tones, &n)) return 0;
    } else {
      if (cp_cnt <= MFSK16_MAX_MSG) {
        s_msg_cp[cp_cnt] = ucp;
        s_cur_ci = cp_cnt++;
      }
      if (!fec_send_code(mfsk_varicode[b1], s_tones, &n)) return 0;
    }
  }
  s_cur_ci = 0;

  // FLUSH: CR EOT CR + 1 + preamble нулей
  if (!fec_send_code(mfsk_varicode['\r'], s_tones, &n)) return 0;
  if (!fec_send_code(mfsk_varicode[4],   s_tones, &n)) return 0;   // EOT
  if (!fec_send_code(mfsk_varicode['\r'], s_tones, &n)) return 0;
  if (!fec_send_bit(1, s_tones, &n)) return 0;

  for (int i = 0; i < s_preamble; i++) {
    if (!fec_send_bit(0, s_tones, &n)) return 0;
  }

  // Gray-маппинг на месте в s_tones
  for (uint16_t i = 0; i < n; i++) {
    s_tones[i] = mfsk16_grayencode(s_tones[i] & (s_numtones - 1));
  }
  s_total = n;
  return s_total;
}

// ----------------------------------------------------------------------------
// Сервис: выдать тон по абсолютному расписанию
// ----------------------------------------------------------------------------
static bool mfsk16_service(void) {
  if (s_finished) return true;

  // На быстрых подрежимах MFSK-22/31/32/64/128 (symbol_us < 64 мс) удерживаем
  // жёсткую сетку тонов без вмешательства I2C OLED и задержек loop()
  if (s_symbol_us < 64000UL) {
    while (s_pos < s_total) {
      uint64_t t_slot = s_t0 + (uint64_t)s_pos * s_symbol_us;
      while (time_us_64() < t_slot) {
        tight_loop_contents();
      }
      if (!vfo_tone(s_tones[s_pos])) {
        diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);
        led_tx(false);
        return false;
      }
      s_pos++;
      if ((s_pos & 15u) == 0) wd_report(WD_CH_MAIN_LOOP);
    }
    uint64_t t_end = s_t0 + (uint64_t)s_total * s_symbol_us;
    while (time_us_64() < t_end) {
      tight_loop_contents();
    }
    s_finished = true;
    vfo_key(false);
    led_tx(false);
    return true;
  }

  uint64_t now = time_us_64();
  uint64_t t_slot = s_t0 + (uint64_t)s_pos * s_symbol_us;

  if (now < t_slot) return true;
  if (s_pos >= s_total) {
    s_finished = true;
    vfo_key(false);
    led_tx(false);
    if (Serial) Serial.println('"');
    return true;
  }

  if (!vfo_tone(s_tones[s_pos])) {
    diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);
    led_tx(false);
    return false;
  }
  uint8_t ci = s_tone_ci[s_pos];
  uint16_t cp = (ci != s_printed_ci) ? s_msg_cp[ci] : 0;
  s_printed_ci = ci;
  if (cp) disp_put_cp(cp);
  disp_tx_slot_us(s_symbol_us);
  gui_status_set_char(cp, s_pos, s_total);
  led_tx(true);
  s_pos++;
  return true;
}

static void mfsk16_start(uint64_t t0_us) {
  s_t0 = t0_us;
  s_pos = 0;
  s_printed_ci = 0;
  s_finished = (s_total == 0);
  if (!s_finished) gui_status_set_char(0, 0, s_total);
  vfo_key(true);
  led_tx(true);
}

static void mfsk16_abort(void) {
  s_finished = true;
  vfo_key(false);
  led_tx(false);
  if (Serial) Serial.println(F("\" (abort)"));
}


static bool mfsk16_is_finished(void) { return s_finished; }

bool mfsk16_load_message(const char* msg) {
  if (!msg || !*msg) return false;
  return mfsk16_encode(msg, nullptr, 0) > 0;
}

static const Mode s_mfsk16 = {
  .desc        = mfsk16_desc,
  .encode      = mfsk16_encode,
  .start       = mfsk16_start,
  .service     = mfsk16_service,
  .abort       = mfsk16_abort,
  .is_finished = mfsk16_is_finished,
};

const Mode* mode_mfsk16(void) { return &s_mfsk16; }

