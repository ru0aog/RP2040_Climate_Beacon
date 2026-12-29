// ============================================================================
// src/modes/dominoex.cpp — мода DominoEX 8 (18 тонов, 15.625 Гц, 128 мс,
// nibble-varicode, IFK+ +2, RSID 86). Неблокирующий Mode-контракт.
// Порт из thor_modem.cpp (RP2040_beacon).
// ============================================================================

#include "mode_iface.h"
#include "dominoex.h"
#include "mfsk_engine.h"
#include "../vfo/vfo_iface.h"
#include "../vfo/vfo.h"
#include "../diagnostics.h"
#include "../beacon_state.h"
#include "../disp/disp.h"
#include "../led.h"
#include "../ui/gui_status.h"

// ----------------------------------------------------------------------------
// Параметры DominoEX 8
// ----------------------------------------------------------------------------
#define DOMEX_NUMTONES      18
#define DOMEX_STEP_MHZ      15625ULL     // 15.625 Гц
#define DOMEX_SYMBOL_US     128000UL
#define DOMEX_MAX_MSG       80

static ModeDesc s_desc = {
  .id              = MODE_DOMINOEX,
  .ntones          = DOMEX_NUMTONES,
  .step_mHz        = DOMEX_STEP_MHZ,
  .symbol_us       = DOMEX_SYMBOL_US,
  .narrowband      = false,
  .max_msg_len     = DOMEX_MAX_MSG,
  .base_offset_mHz = -132812,       // -8.5 * 15.625 Гц — центр полосы
};

void dominoex_set_submode(uint32_t submode) {
  switch (submode) {
    case 4:
      s_desc.step_mHz = 7813ULL;  s_desc.symbol_us = 256000UL;
      s_desc.base_offset_mHz = -66406;  s_desc.narrowband = false; break;
    case 5:
      s_desc.step_mHz = 10767ULL; s_desc.symbol_us = 185760UL;
      s_desc.base_offset_mHz = -91516;  s_desc.narrowband = false; break;
    case 11:
      s_desc.step_mHz = 10767ULL; s_desc.symbol_us = 92880UL;
      s_desc.base_offset_mHz = -91516;  s_desc.narrowband = false; break;
    case 16:
      s_desc.step_mHz = 15625ULL; s_desc.symbol_us = 64000UL;
      s_desc.base_offset_mHz = -132812; s_desc.narrowband = false; break;
    case 22:
      s_desc.step_mHz = 21533ULL; s_desc.symbol_us = 46440UL;
      s_desc.base_offset_mHz = -183031; s_desc.narrowband = false; break;
    case 8:
    default:
      s_desc.step_mHz = 15625ULL; s_desc.symbol_us = 128000UL;
      s_desc.base_offset_mHz = -132812; s_desc.narrowband = false; break;
  }
}


static const ModeDesc* dominoex_desc(void) { return &s_desc; }

// ----------------------------------------------------------------------------
// Состояние сеанса
// ----------------------------------------------------------------------------
#define s_tones   ((uint8_t*)(g_mode_scratch + 0))
#define s_tone_ci ((uint8_t*)(g_mode_scratch + (DOMEX_MAX_MSG * 6)))
static uint16_t s_total;
static uint16_t s_pos;
static uint64_t s_t0;
static bool     s_finished;
static uint8_t  s_prevtone;
static uint16_t s_msg_cp[DOMEX_MAX_MSG + 1];
static uint8_t  s_cur_ci;
static uint8_t  s_printed_ci;

// ----------------------------------------------------------------------------
// Nibble-varicode DominoEX (вербатим из thor_modem.cpp / dominovar.cxx)
// varicode[512][3]: 0..255 — primary, 256..511 — secondary.
// Первый nibble < 8, продолжения имеют старший бит (0x8).
// ----------------------------------------------------------------------------
const uint8_t domino_varicode[512][3] = {
  /* Primary alphabet */
  { 1,15, 9}, { 1,15,10}, { 1,15,11}, { 1,15,12}, { 1,15,13}, { 1,15,14}, { 1,15,15}, { 2, 8, 8},
  { 2,12, 0}, { 2, 8, 9}, { 2, 8,10}, { 2, 8,11}, { 2, 8,12}, { 2,13, 0}, { 2, 8,13}, { 2, 8,14},
  { 2, 8,15}, { 2, 9, 8}, { 2, 9, 9}, { 2, 9,10}, { 2, 9,11}, { 2, 9,12}, { 2, 9,13}, { 2, 9,14},
  { 2, 9,15}, { 2,10, 8}, { 2,10, 9}, { 2,10,10}, { 2,10,11}, { 2,10,12}, { 2,10,13}, { 2,10,14},
  { 0, 0, 0}, { 7,11, 0}, { 0, 8,14}, { 0,10,11}, { 0, 9,10}, { 0, 9, 9}, { 0, 8,15}, { 7,10, 0},
  { 0, 8,12}, { 0, 8,11}, { 0, 9,13}, { 0, 8, 8}, { 2,11, 0}, { 7,14, 0}, { 7,13, 0}, { 0, 8, 9},
  { 3,15, 0}, { 4,10, 0}, { 4,15, 0}, { 5, 9, 0}, { 6, 8, 0}, { 5,12, 0}, { 5,14, 0}, { 6,12, 0},
  { 6,11, 0}, { 6,14, 0}, { 0, 8,10}, { 0, 8,13}, { 0,10, 8}, { 7,15, 0}, { 0, 9,15}, { 7,12, 0},
  { 0, 9, 8}, { 3, 9, 0}, { 4,14, 0}, { 3,12, 0}, { 3,14, 0}, { 3, 8, 0}, { 4,12, 0}, { 5, 8, 0},
  { 5,10, 0}, { 3,10, 0}, { 7, 8, 0}, { 6,10, 0}, { 4,11, 0}, { 4, 8, 0}, { 4,13, 0}, { 3,11, 0},
  { 4, 9, 0}, { 6,15, 0}, { 3,13, 0}, { 2,15, 0}, { 2,14, 0}, { 5,11, 0}, { 6,13, 0}, { 5,13, 0},
  { 5,15, 0}, { 6, 9, 0}, { 7, 9, 0}, { 0,10,14}, { 0,10, 9}, { 0,10,15}, { 0,10,10}, { 0, 9,12},
  { 0, 9,11}, { 4, 0, 0}, { 1,11, 0}, { 0,12, 0}, { 0,11, 0}, { 1, 0, 0}, { 0,15, 0}, { 1, 9, 0},
  { 0,10, 0}, { 5, 0, 0}, { 2,10, 0}, { 1,14, 0}, { 0, 9, 0}, { 0,14, 0}, { 6, 0, 0}, { 3, 0, 0},
  { 1, 8, 0}, { 2, 8, 0}, { 7, 0, 0}, { 0, 8, 0}, { 2, 0, 0}, { 0,13, 0}, { 1,13, 0}, { 1,12, 0},
  { 1,15, 0}, { 1,10, 0}, { 2, 9, 0}, { 0,10,12}, { 0, 9,14}, { 0,10,13}, { 0,11, 8}, { 2,10,15},
  { 2,11, 8}, { 2,11, 9}, { 2,11,10}, { 2,11,11}, { 2,11,12}, { 2,11,13}, { 2,11,14}, { 2,11,15},
  { 2,12, 8}, { 2,12, 9}, { 2,12,10}, { 2,12,11}, { 2,12,12}, { 2,12,13}, { 2,12,14}, { 2,12,15},
  { 2,13, 8}, { 2,13, 9}, { 2,13,10}, { 2,13,11}, { 2,13,12}, { 2,13,13}, { 2,13,14}, { 2,13,15},
  { 2,14, 8}, { 2,14, 9}, { 2,14,10}, { 2,14,11}, { 2,14,12}, { 2,14,13}, { 2,14,14}, { 2,14,15},
  { 0,11, 9}, { 0,11,10}, { 0,11,11}, { 0,11,12}, { 0,11,13}, { 0,11,14}, { 0,11,15}, { 0,12, 8},
  { 0,12, 9}, { 0,12,10}, { 0,12,11}, { 0,12,12}, { 0,12,13}, { 0,12,14}, { 0,12,15}, { 0,13, 8},
  { 0,13, 9}, { 0,13,10}, { 0,13,11}, { 0,13,12}, { 0,13,13}, { 0,13,14}, { 0,13,15}, { 0,14, 8},
  { 0,14, 9}, { 0,14,10}, { 0,14,11}, { 0,14,12}, { 0,14,13}, { 0,14,14}, { 0,14,15}, { 0,15, 8},
  { 0,15, 9}, { 0,15,10}, { 0,15,11}, { 0,15,12}, { 0,15,13}, { 0,15,14}, { 0,15,15}, { 1, 8, 8},
  { 1, 8, 9}, { 1, 8,10}, { 1, 8,11}, { 1, 8,12}, { 1, 8,13}, { 1, 8,14}, { 1, 8,15}, { 1, 9, 8},
  { 1, 9, 9}, { 1, 9,10}, { 1, 9,11}, { 1, 9,12}, { 1, 9,13}, { 1, 9,14}, { 1, 9,15}, { 1,10, 8},
  { 1,10, 9}, { 1,10,10}, { 1,10,11}, { 1,10,12}, { 1,10,13}, { 1,10,14}, { 1,10,15}, { 1,11, 8},
  { 1,11, 9}, { 1,11,10}, { 1,11,11}, { 1,11,12}, { 1,11,13}, { 1,11,14}, { 1,11,15}, { 1,12, 8},
  { 1,12, 9}, { 1,12,10}, { 1,12,11}, { 1,12,12}, { 1,12,13}, { 1,12,14}, { 1,12,15}, { 1,13, 8},
  { 1,13, 9}, { 1,13,10}, { 1,13,11}, { 1,13,12}, { 1,13,13}, { 1,13,14}, { 1,13,15}, { 1,14, 8},
  { 1,14, 9}, { 1,14,10}, { 1,14,11}, { 1,14,12}, { 1,14,13}, { 1,14,14}, { 1,14,15}, { 1,15, 8},

  /* Secondary alphabet */
  { 6,15, 9}, { 6,15,10}, { 6,15,11}, { 6,15,12}, { 6,15,13}, { 6,15,14}, { 6,15,15}, { 7, 8, 8},
  { 4,10,12}, { 7, 8, 9}, { 7, 8,10}, { 7, 8,11}, { 7, 8,12}, { 4,10,13}, { 7, 8,13}, { 7, 8,14},
  { 7, 8,15}, { 7, 9, 8}, { 7, 9, 9}, { 7, 9,10}, { 7, 9,11}, { 7, 9,12}, { 7, 9,13}, { 7, 9,14},
  { 7, 9,15}, { 7,10, 8}, { 7,10, 9}, { 7,10,10}, { 7,10,11}, { 7,10,12}, { 7,10,13}, { 7,10,14},
  { 3, 8, 8}, { 4,15,11}, { 5, 8,14}, { 5,10,11}, { 5, 9,10}, { 5, 9, 9}, { 5, 8,15}, { 4,15,10},
  { 5, 8,12}, { 5, 8,11}, { 5, 9,13}, { 5, 8, 8}, { 4,10,11}, { 4,15,14}, { 4,15,13}, { 5, 8, 9},
  { 4,11,15}, { 4,12,10}, { 4,12,15}, { 4,13, 9}, { 4,14, 8}, { 4,13,12}, { 4,13,14}, { 4,14,12},
  { 4,14,11}, { 4,14,14}, { 5, 8,10}, { 5, 8,13}, { 5,10, 8}, { 4,15,15}, { 5, 9,15}, { 4,15,12},
  { 5, 9, 8}, { 4,11, 9}, { 4,12,14}, { 4,11,12}, { 4,11,14}, { 4,11, 8}, { 4,12,12}, { 4,13, 8},
  { 4,13,10}, { 4,11,10}, { 4,15, 8}, { 4,14,10}, { 4,12,11}, { 4,12, 8}, { 4,12,13}, { 4,11,11},
  { 4,12, 9}, { 4,14,15}, { 4,11,13}, { 4,10,15}, { 4,10,14}, { 4,13,11}, { 4,14,13}, { 4,13,13},
  { 4,13,15}, { 4,14, 9}, { 4,15, 9}, { 5,10,14}, { 5,10, 9}, { 5,10,15}, { 5,10,10}, { 5, 9,12},
  { 5, 9,11}, { 3, 8,12}, { 4, 9,11}, { 4, 8,12}, { 4, 8,11}, { 3, 8, 9}, { 4, 8,15}, { 4, 9, 9},
  { 4, 8,10}, { 3, 8,13}, { 4,10,10}, { 4, 9,14}, { 4, 8, 9}, { 4, 8,14}, { 3, 8,14}, { 3, 8,11},
  { 4, 9, 8}, { 4,10, 8}, { 3, 8,15}, { 4, 8, 8}, { 3, 8,10}, { 4, 8,13}, { 4, 9,13}, { 4, 9,12},
  { 4, 9,15}, { 4, 9,10}, { 4,10, 9}, { 5,10,12}, { 5, 9,14}, { 5,10,12}, { 5,11, 8}, { 7,10,15},
  { 7,11, 8}, { 7,11, 9}, { 7,11,10}, { 7,11,11}, { 7,11,12}, { 7,11,13}, { 7,11,14}, { 7,11,15},
  { 7,12, 8}, { 7,12, 9}, { 7,12,10}, { 7,12,11}, { 7,12,12}, { 7,12,13}, { 7,12,14}, { 7,12,15},
  { 7,13, 8}, { 7,13, 9}, { 7,13,10}, { 7,13,11}, { 7,13,12}, { 7,13,13}, { 7,13,14}, { 7,13,15},
  { 7,14, 8}, { 7,14, 9}, { 7,14,10}, { 7,14,11}, { 7,14,12}, { 7,14,13}, { 7,14,14}, { 7,14,15},
  { 5,11, 9}, { 5,11,10}, { 5,11,11}, { 5,11,12}, { 5,11,13}, { 5,11,14}, { 5,11,15}, { 5,12, 8},
  { 5,12, 9}, { 5,12,10}, { 5,12,11}, { 5,12,12}, { 5,12,13}, { 5,12,14}, { 5,12,15}, { 5,13, 8},
  { 5,13, 9}, { 5,13,10}, { 5,13,11}, { 5,13,12}, { 5,13,13}, { 5,13,14}, { 5,13,15}, { 5,14, 8},
  { 5,14, 9}, { 5,14,10}, { 5,14,11}, { 5,14,12}, { 5,14,13}, { 5,14,14}, { 5,14,15}, { 5,15, 8},
  { 5,15, 9}, { 5,15,10}, { 5,15,11}, { 5,15,12}, { 5,15,13}, { 5,15,14}, { 5,15,15}, { 6, 8, 8},
  { 6, 8, 9}, { 6, 8,10}, { 6, 8,11}, { 6, 8,12}, { 6, 8,13}, { 6, 8,14}, { 6, 8,15}, { 6, 9, 8},
  { 6, 9, 9}, { 6, 9,10}, { 6, 9,11}, { 6, 9,12}, { 6, 9,13}, { 6, 9,14}, { 6, 9,15}, { 6,10, 8},
  { 6,10, 9}, { 6,10,10}, { 6,10,11}, { 6,10,12}, { 6,10,13}, { 6,10,14}, { 6,10,15}, { 6,11, 8},
  { 6,11, 9}, { 6,11,10}, { 6,11,11}, { 6,11,12}, { 6,11,13}, { 6,11,14}, { 6,11,15}, { 6,12, 8},
  { 6,12, 9}, { 6,12,10}, { 6,12,11}, { 6,12,12}, { 6,12,13}, { 6,12,14}, { 6,12,15}, { 6,13, 8},
  { 6,13, 9}, { 6,13,10}, { 6,13,11}, { 6,13,12}, { 6,13,13}, { 6,13,14}, { 6,13,15}, { 6,14, 8},
  { 6,14, 9}, { 6,14,10}, { 6,14,11}, { 6,14,12}, { 6,14,13}, { 6,14,14}, { 6,14,15}, { 6,15, 8},
};

// ----------------------------------------------------------------------------
// IFK+ +2: тон = (prev + nibble + 2) % 18
// ----------------------------------------------------------------------------
static bool dominoex_emit_sym(uint8_t sym, uint8_t* out, uint16_t* n) {
  if (*n >= DOMEX_MAX_MSG * 6)
    return false;

  uint8_t tone = (uint8_t)((s_prevtone + sym + 2) % DOMEX_NUMTONES);
  s_prevtone = tone;
  s_tone_ci[*n] = s_cur_ci;
  out[(*n)++] = tone;
  return true;
}

// dominoex::sendchar: первый nibble всегда, продолжения — пока установлен 0x8
static bool dominoex_send_char(uint8_t c, bool secondary, uint8_t* out, uint16_t* n) {
  const uint8_t* code = domino_varicode[c + (secondary ? 256 : 0)];
  if (!dominoex_emit_sym(code[0], out, n)) return false;
  for (int k = 1; k < 3; k++) {
    if (!(code[k] & 0x8)) break;
    if (!dominoex_emit_sym(code[k], out, n)) return false;
  }
  return true;
}

static bool dominoex_send_idle(uint8_t* out, uint16_t* n) {
  return dominoex_send_char(0, true, out, n);   // secondary NUL
}

// ----------------------------------------------------------------------------
// Кодирование: текст -> тоны (idle, START, payload, END, FLUSH)
// ----------------------------------------------------------------------------
static uint16_t dominoex_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {
  (void)tones;
  (void)buf_size;

  if (!msg)
    return 0;

  if (strlen(msg) > DOMEX_MAX_MSG)
    return 0;

  s_total = 0;
  s_prevtone = 0;
  s_msg_cp[0] = 0;
  s_cur_ci = 0;

  uint16_t n = 0;

  // PREAMBLE: 8× idle (прогрев АРУ приёмника и захват тактов до первого символа текста)
  for (int i = 0; i < 8; i++)
    if (!dominoex_send_idle(s_tones, &n)) return 0;

  // START: CR STX CR
  if (!dominoex_send_char('\r', false, s_tones, &n)) return 0;
  if (!dominoex_send_char(2,    false, s_tones, &n)) return 0;   // STX
  if (!dominoex_send_char('\r', false, s_tones, &n)) return 0;

  // Полезная нагрузка
  uint8_t cp_cnt = 1;
  for (const char* p = msg; *p; ) {
    uint8_t b1 = (uint8_t)*p++;
    uint16_t ucp = b1;
    if ((b1 == 0xD0 || b1 == 0xD1) && *p) {
      uint8_t b2 = (uint8_t)*p++;
      ucp = ((uint16_t)(b1 & 0x1F) << 6) | (b2 & 0x3F);
      s_msg_cp[cp_cnt] = ucp;
      s_cur_ci = cp_cnt++;
      if (!dominoex_send_char(b1, false, s_tones, &n)) return 0;
      if (!dominoex_send_char(b2, false, s_tones, &n)) return 0;
    } else {
      s_msg_cp[cp_cnt] = ucp;
      s_cur_ci = cp_cnt++;
      if (!dominoex_send_char(b1, false, s_tones, &n)) return 0;
    }
  }

  s_cur_ci = 0;
  // END: CR EOT CR
  if (!dominoex_send_char('\r', false, s_tones, &n)) return 0;
  if (!dominoex_send_char(4,    false, s_tones, &n)) return 0;   // EOT
  if (!dominoex_send_char('\r', false, s_tones, &n)) return 0;

  // FLUSH по fldigi flushtx(): 4 нулевых ниббла (пробелы первичного алфавита {0,0,0})
  for (int i = 0; i < 4; i++)
    if (!dominoex_emit_sym(0, s_tones, &n)) return 0;

  s_total = n;
  return s_total;
}

// ----------------------------------------------------------------------------
// Сервис: выдать тон по абсолютному расписанию
// ----------------------------------------------------------------------------
static bool dominoex_service(void) {
  if (s_finished) return true;
  uint64_t now = time_us_64();
  uint64_t t_slot = s_t0 + (uint64_t)s_pos * s_desc.symbol_us;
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
  uint16_t cp = (ci > s_printed_ci) ? s_msg_cp[ci] : 0;
  if (ci > s_printed_ci) {
    s_printed_ci = ci;
    if (cp) disp_put_cp(cp);
  }
  gui_status_set_char(cp, s_pos, s_total);
  led_tx(true);
  s_pos++;
  return true;
}

static void dominoex_start(uint64_t t0_us) {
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

static void dominoex_abort(void) {
  s_finished = true;
  vfo_key(false);
  led_tx(false);
  if (Serial) Serial.println(F("\" (abort)"));
}

static bool dominoex_is_finished(void) { return s_finished; }

bool dominoex_load_message(const char* msg) {
  if (!msg || !*msg) return false;
  return dominoex_encode(msg, nullptr, 0) > 0;
}

static const Mode s_dominoex = {
  .desc        = dominoex_desc,
  .encode      = dominoex_encode,
  .start       = dominoex_start,
  .service     = dominoex_service,
  .abort       = dominoex_abort,
  .is_finished = dominoex_is_finished,
};

const Mode* mode_dominoex(void) { return &s_dominoex; }

