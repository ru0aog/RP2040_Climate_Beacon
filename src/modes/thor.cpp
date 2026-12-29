// ============================================================================
// src/modes/thor.cpp — режимы THOR 11/8 (18 тонов).
// THOR 11: 10.7666015625 Гц, 92879 мкс; THOR 8: 15.625 Гц, 128000 мкс.
// FEC K=7, перемежитель 4×10, IFK+ +2.
// Преамбула 16 символов, START/END и FLUSH по схеме fldigi.
// Неблокирующий Mode-контракт. Порт из thor_modem.cpp (RP2040_beacon).
// ============================================================================

#include "mode_iface.h"
#include "thor.h"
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
// Общие параметры семейства THOR (включая THOR 25x4, 50x1, 50x2, 100)
// ----------------------------------------------------------------------------
#define THOR_NUMTONES         18
#define THOR_PREAMBLE_SYMBOLS 16
#define THOR_MAX_MSG          80
#define THOR_MAX_TONES_BUF    2048  // 2048 * 2 = 4096 Б = sizeof(g_mode_scratch)

#define THOR_POLY1            0x6d
#define THOR_POLY2            0x4f
#define THOR_K15_POLY1        044735u
#define THOR_K15_POLY2        063057u
#define THOR_IL_SIZE          4
#define THOR_MAX_IL_DEPTH     50

// THOR 11: 10.7666015625 Гц, 92879 мкс, RSID 143
#define THOR11_STEP_MHZ       10767ULL
#define THOR11_SYMBOL_US      92879UL

static uint8_t  s_il_depth     = 10;
static uint8_t  s_flush_chars  = 4;
static bool     s_use_k15      = false;
static bool     s_is_micro     = false;

static ModeDesc s_desc_thor11 = {
  .id              = MODE_THOR,
  .ntones          = THOR_NUMTONES,
  .step_mHz        = THOR11_STEP_MHZ,
  .symbol_us       = THOR11_SYMBOL_US,
  .narrowband      = true,
  .max_msg_len     = THOR_MAX_MSG,
  .base_offset_mHz = -91516,
};

void thor_set_submode(uint32_t submode) {
  s_il_depth    = 10;
  s_flush_chars = 4;
  s_use_k15     = false;
  s_is_micro    = false;

  switch (submode) {
    case 2:   // THOR Micro: SR=8000, symlen=4000, doublespaced=1 -> 2 Гц, 500 мс
      s_desc_thor11.step_mHz = 2000ULL;   s_desc_thor11.symbol_us = 500000UL;
      s_desc_thor11.base_offset_mHz = -17000;  s_desc_thor11.narrowband = true;
      s_il_depth = 4; s_is_micro = true; break;
    case 4:   // THOR 4: SR=8000, symlen=2048, doublespaced=2 -> 7.8125 Гц, 256 мс
      s_desc_thor11.step_mHz = 7812ULL;   s_desc_thor11.symbol_us = 256000UL;
      s_desc_thor11.base_offset_mHz = -66402;  s_desc_thor11.narrowband = true;  break;
    case 5:   // THOR 5: SR=11025, symlen=2048, doublespaced=2 -> 10.7666 Гц, 185.76 мс
      s_desc_thor11.step_mHz = 10767ULL;  s_desc_thor11.symbol_us = 185760UL;
      s_desc_thor11.base_offset_mHz = -91516;  s_desc_thor11.narrowband = true;  break;
    case 8:   // THOR 8: SR=8000, symlen=1024, doublespaced=2 -> 15.625 Гц, 128 мс
      s_desc_thor11.step_mHz = 15625ULL;  s_desc_thor11.symbol_us = 128000UL;
      s_desc_thor11.base_offset_mHz = -132812; s_desc_thor11.narrowband = false; break;
    case 16:  // THOR 16: SR=8000, symlen=512, doublespaced=1 -> 15.625 Гц, 64 мс
      s_desc_thor11.step_mHz = 15625ULL;  s_desc_thor11.symbol_us = 64000UL;
      s_desc_thor11.base_offset_mHz = -132812; s_desc_thor11.narrowband = false; break;
    case 22:  // THOR 22: SR=11025, symlen=512, doublespaced=1 -> 21.533 Гц, 46.44 мс
      s_desc_thor11.step_mHz = 21533ULL;  s_desc_thor11.symbol_us = 46440UL;
      s_desc_thor11.base_offset_mHz = -183031; s_desc_thor11.narrowband = false; break;
    case 25:  // THOR 25x4: SR=8000, symlen=320, doublespaced=4 -> 100 Гц, 40 мс, K=15
      s_desc_thor11.step_mHz = 100000ULL; s_desc_thor11.symbol_us = 40000UL;
      s_desc_thor11.base_offset_mHz = -850000; s_desc_thor11.narrowband = false;
      s_il_depth = 50; s_flush_chars = 40; s_use_k15 = true; break;
    case 50:  // THOR 50x1: SR=8000, symlen=160, doublespaced=1 -> 50 Гц, 20 мс, K=15
      s_desc_thor11.step_mHz = 50000ULL;  s_desc_thor11.symbol_us = 20000UL;
      s_desc_thor11.base_offset_mHz = -425000; s_desc_thor11.narrowband = false;
      s_il_depth = 50; s_flush_chars = 40; s_use_k15 = true; break;
    case 52:  // THOR 50x2: SR=8000, symlen=160, doublespaced=2 -> 100 Гц, 20 мс, K=15
      s_desc_thor11.step_mHz = 100000ULL; s_desc_thor11.symbol_us = 20000UL;
      s_desc_thor11.base_offset_mHz = -850000; s_desc_thor11.narrowband = false;
      s_il_depth = 50; s_flush_chars = 40; s_use_k15 = true; break;
    case 100: // THOR 100: SR=8000, symlen=80, doublespaced=1 -> 100 Гц, 10 мс, K=15
      s_desc_thor11.step_mHz = 100000ULL; s_desc_thor11.symbol_us = 10000UL;
      s_desc_thor11.base_offset_mHz = -850000; s_desc_thor11.narrowband = false;
      s_il_depth = 50; s_flush_chars = 40; s_use_k15 = true; break;
    case 11:
    default:  // THOR 11: SR=11025, symlen=1024, doublespaced=1 -> 10.7666 Гц, 92.88 мс
      s_desc_thor11.step_mHz = THOR11_STEP_MHZ; s_desc_thor11.symbol_us = THOR11_SYMBOL_US;
      s_desc_thor11.base_offset_mHz = -91516;   s_desc_thor11.narrowband = true;  break;
  }
}

static const ModeDesc* thor_desc(void)  { return &s_desc_thor11; }

// ----------------------------------------------------------------------------
// Состояние сеанса (ровно 4096 Б в g_mode_scratch)
// ----------------------------------------------------------------------------
#define s_tones   ((uint8_t*)(g_mode_scratch + 0))
#define s_tone_ci ((uint8_t*)(g_mode_scratch + THOR_MAX_TONES_BUF))
static uint16_t s_total;
static uint16_t s_pos;
static uint64_t s_t0;
static bool     s_finished;
static uint8_t  s_prevtone;
static uint16_t s_msg_cp[THOR_MAX_MSG + 1];
static uint8_t  s_cur_ci;
static uint8_t  s_printed_ci;

// ----------------------------------------------------------------------------
// FEC: свёрточный код K=7 или K=15 + перемежитель 4×s_il_depth
// ----------------------------------------------------------------------------
static uint32_t enc_shreg = 0;
static uint8_t  il_table[THOR_MAX_IL_DEPTH * THOR_IL_SIZE * THOR_IL_SIZE];
static uint32_t fec_bitshreg = 0;
static int      fec_bitstate = 0;

static inline uint8_t* il_tab(int i, int j, int k) {
  return &il_table[(THOR_IL_SIZE * THOR_IL_SIZE * i) + (THOR_IL_SIZE * j) + k];
}

static void il_symbols(uint8_t* psyms) {
  for (int k = 0; k < s_il_depth; k++) {
    for (int i = 0; i < THOR_IL_SIZE; i++)
      for (int j = 0; j < THOR_IL_SIZE - 1; j++)
        *il_tab(k, i, j) = *il_tab(k, i, j + 1);
    for (int i = 0; i < THOR_IL_SIZE; i++)
      *il_tab(k, i, THOR_IL_SIZE - 1) = psyms[i];
    for (int i = 0; i < THOR_IL_SIZE; i++)
      psyms[i] = *il_tab(k, i, THOR_IL_SIZE - i - 1);
  }
}

static void il_bits(uint32_t* pbits) {
  uint8_t syms[THOR_IL_SIZE];
  for (int i = 0; i < THOR_IL_SIZE; i++)
    syms[i] = (uint8_t)((*pbits >> (THOR_IL_SIZE - i - 1)) & 1u);
  il_symbols(syms);
  uint32_t v = 0;
  for (int i = 0; i < THOR_IL_SIZE; i++) v = (v << 1) | syms[i];
  *pbits = v;
}

static void fec_reset() {
  enc_shreg = 0;
  memset(il_table, 0, sizeof(il_table));
  fec_bitshreg = 0;
  fec_bitstate = 0;
}

static inline uint8_t thor_encode_bit(uint8_t bit) {
  enc_shreg = (enc_shreg << 1) | (bit & 1u);
  uint32_t p1 = s_use_k15 ? THOR_K15_POLY1 : THOR_POLY1;
  uint32_t p2 = s_use_k15 ? THOR_K15_POLY2 : THOR_POLY2;
  uint8_t o0 = (uint8_t)__builtin_parity(enc_shreg & p1);
  uint8_t o1 = (uint8_t)__builtin_parity(enc_shreg & p2);
  return (uint8_t)(o0 | (o1 << 1));
}

// Выдача 4-битного символа после перемежителя: IFK+ +2, тон → s_tones[]
static bool thor_emit_sym(uint8_t sym, uint8_t* out, uint16_t* n) {
  if (*n >= THOR_MAX_TONES_BUF)
    return false;

  uint8_t tone = (uint8_t)((s_prevtone + sym + 2) % THOR_NUMTONES);
  s_prevtone = tone;
  s_tone_ci[*n] = s_cur_ci;
  out[(*n)++] = tone;
  return true;
}

static bool fec_send_bit(uint8_t bit, uint8_t* out, uint16_t* n) {
  uint8_t data = thor_encode_bit(bit);
  for (int i = 0; i < 2; i++) {
    fec_bitshreg = (fec_bitshreg << 1) | ((data >> i) & 1u);
    fec_bitstate++;
    if (fec_bitstate == THOR_IL_SIZE) {
      il_bits(&fec_bitshreg);
      if (!thor_emit_sym((uint8_t)(fec_bitshreg & 0x0F), out, n))
        return false;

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

// thorvarienc: sec=0 → mfsk_varicode[c], sec=1 → thor_varicode[c-' ']
static const char* thorvarienc(uint8_t c, int sec) {
  if (sec == 1 && c >= ' ' && c <= 'z') return thor_varicode[c - ' '];
  return mfsk_varicode[c];
}

static bool thor_send_coded(uint8_t c, int sec, uint8_t* out, uint16_t* n) {
  return fec_send_code(thorvarienc(c, sec), out, n);
}

// Общий энкодер для THOR 8/11 (разница только в symbol_us и numtones)
static uint16_t thor_encode_common(const char* msg,
                                   uint8_t* tones,
                                   uint16_t buf_size) {
  if (!msg || !*msg)
    return 0;

  if (strlen(msg) > THOR_MAX_MSG)
    return 0;

  (void)tones;
  (void)buf_size;

  s_total = 0;
  fec_reset();
  s_prevtone = 0;
  s_msg_cp[0] = 0;
  s_cur_ci = 0;

  uint16_t n = 0;
  uint8_t* const out = s_tones;

  // ----------------------------------------------------------
  // PREAMBLE: 16 прямых нулевых символов IFK+ + 1 кодированный NUL
  // ----------------------------------------------------------
  for (int i = 0; i < THOR_PREAMBLE_SYMBOLS; i++) {
    if (!thor_emit_sym(0, out, &n))
      return 0;
  }
  if (!thor_send_coded(0, 0, out, &n))
    return 0;

  // ----------------------------------------------------------
  // START: CR [STX] CR
  // ----------------------------------------------------------
  if (!thor_send_coded('\r', 0, out, &n))
    return 0;
  if (!s_is_micro) {
    if (!thor_send_coded(2, 0, out, &n))
      return 0;
    if (!thor_send_coded('\r', 0, out, &n))
      return 0;
  }

  // ----------------------------------------------------------
  // DATA
  // ----------------------------------------------------------
  uint8_t cp_cnt = 1;
  for (const char* p = msg; *p; ) {
    uint8_t b1 = (uint8_t)*p++;
    uint16_t ucp = b1;
    if ((b1 == 0xD0 || b1 == 0xD1) && *p) {
      uint8_t b2 = (uint8_t)*p++;
      ucp = ((uint16_t)(b1 & 0x1F) << 6) | (b2 & 0x3F);
      if (cp_cnt <= THOR_MAX_MSG) {
        s_msg_cp[cp_cnt] = ucp;
        s_cur_ci = cp_cnt++;
      }
      if (!thor_send_coded(b1, 0, out, &n)) return 0;
      if (!thor_send_coded(b2, 0, out, &n)) return 0;
    } else {
      if (cp_cnt <= THOR_MAX_MSG) {
        s_msg_cp[cp_cnt] = ucp;
        s_cur_ci = cp_cnt++;
      }
      if (!thor_send_coded(b1, 0, out, &n)) return 0;
    }
  }
  s_cur_ci = 0;

  // ----------------------------------------------------------
  // END: CR [EOT] CR
  // ----------------------------------------------------------
  if (!thor_send_coded('\r', 0, out, &n))
    return 0;
  if (!s_is_micro) {
    if (!thor_send_coded(4, 0, out, &n))
      return 0;
    if (!thor_send_coded('\r', 0, out, &n))
      return 0;
  }

  // ----------------------------------------------------------
  // FLUSH: 4 кодированных NUL (или 40 для THOR 25x4/50x1/50x2/100)
  // ----------------------------------------------------------
  for (uint8_t i = 0; i < s_flush_chars; i++) {
    if (!thor_send_coded(0, 0, out, &n))
      return 0;
  }

  s_total = n;
  return s_total;
}

static uint16_t thor_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {
  return thor_encode_common(msg, tones, buf_size);
}

// ----------------------------------------------------------------------------
// Сервис: выдать тон по абсолютному расписанию
// ----------------------------------------------------------------------------
// Общий сервис: symbol_us передаётся из desc активной моды
static bool thor_service_common(uint32_t symbol_us) {
  if (s_finished) return true;

  uint64_t now = time_us_64();
  uint64_t t_slot = s_t0 + (uint64_t)s_pos * symbol_us;
  if (now < t_slot) return true;

  if (s_pos >= s_total) {
    s_finished = true;
    vfo_key(false);
    led_tx(false);
    if (Serial) Serial.println(F("[THOR] TX complete"));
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
  uint16_t cp = (ci != s_printed_ci) ? s_msg_cp[ci] : 0;
  s_printed_ci = ci;
  if (cp) disp_put_cp(cp);
  disp_tx_slot_us(symbol_us);
  gui_status_set_char(cp, s_pos, s_total);
  led_tx(true);
  s_pos++;
  return true;
}

static bool thor_service(void)  { return thor_service_common(s_desc_thor11.symbol_us); }

static void thor_start_common(uint64_t t0_us) {
  s_t0 = t0_us;
  s_pos = 0;
  s_printed_ci = 0;
  s_finished = (s_total == 0);
  if (!s_finished) gui_status_set_char(0, 0, s_total);
  vfo_key(true);
  led_tx(true);
}

static void thor_start(uint64_t t0_us)  { thor_start_common(t0_us); }

static void thor_abort(void) {
  s_finished = true;
  s_pos = s_total;
  vfo_key(false);
  led_tx(false);
  if (Serial) Serial.println(F("\" (abort)"));
}


static bool thor_is_finished(void) { return s_finished; }

bool thor_load_message(const char* msg) {
  if (!msg || !*msg) return false;
  return thor_encode(msg, nullptr, 0) > 0;
}

static const Mode s_thor = {
  .desc        = thor_desc,
  .encode      = thor_encode,
  .start       = thor_start,
  .service     = thor_service,
  .abort       = thor_abort,
  .is_finished = thor_is_finished,
};

const Mode* mode_thor(void)  { return &s_thor; }
