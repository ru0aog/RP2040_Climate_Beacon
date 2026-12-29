// ============================================================================
// src/modes/qrss.cpp — реализация кодировщика и таймингов QRSS, DFCW и FSKCW
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "mode_iface.h"
#include "qrss.h"
#include "../vfo/vfo_iface.h"
#include "../vfo/vfo.h"
#include "../diagnostics.h"
#include "../beacon_state.h"
#include "../disp/disp.h"
#include "../led.h"
#include "../ui/gui_status.h"
#include <ctype.h>
#include <string.h>

#define QRSS_MAX_MSG    64
#define QRSS_MAX_ELEMS  (QRSS_MAX_MSG * 10)
#define QRSS_DFCW_SHIFT_MHZ 4000ULL // 4 Гц разнос между точкой и тире в DFCW

static uint8_t  s_dot_sec  = 3;
static uint8_t  s_qrss_var = 0; // 0=QRSS (OOK), 1=DFCW (2-FSK точка/тире), 2=FSKCW (непрерывный 2-FSK)

static ModeDesc s_desc = {
  .id              = MODE_QRSS,
  .ntones          = 1,
  .step_mHz        = 0,
  .symbol_us       = 3000000UL,
  .narrowband      = false,
  .max_msg_len     = QRSS_MAX_MSG,
  .base_offset_mHz = 0,
};

static const ModeDesc* qrss_desc(void) { return &s_desc; }

void qrss_set_submode(uint32_t submode) {
  if (submode >= 200u) {
    s_qrss_var = 2;
    uint32_t d = submode - 200u;
    s_dot_sec = (uint8_t)constrain((int)(d ? d : 3), 1, 60);
    s_desc.ntones = 2;
    s_desc.step_mHz = QRSS_DFCW_SHIFT_MHZ;
    s_desc.base_offset_mHz = -(int64_t)(QRSS_DFCW_SHIFT_MHZ / 2);
  } else if (submode >= 100u) {
    s_qrss_var = 1;
    uint32_t d = submode - 100u;
    s_dot_sec = (uint8_t)constrain((int)(d ? d : 3), 1, 60);
    s_desc.ntones = 2;
    s_desc.step_mHz = QRSS_DFCW_SHIFT_MHZ;
    s_desc.base_offset_mHz = -(int64_t)(QRSS_DFCW_SHIFT_MHZ / 2);
  } else {
    s_qrss_var = 0;
    s_dot_sec = (uint8_t)constrain((int)(submode ? submode : 3), 1, 60);
    s_desc.ntones = 1;
    s_desc.step_mHz = 0;
    s_desc.base_offset_mHz = 0;
  }
  s_desc.symbol_us = (uint32_t)s_dot_sec * 1000000UL;
}

struct qrss_sym_t { char ch; uint8_t len; uint8_t bits; };
static const qrss_sym_t kQrssTab[] = {
  {'A',2,0b01},{'B',4,0b1000},{'C',4,0b1010},{'D',3,0b100},{'E',1,0b0},
  {'F',4,0b0010},{'G',3,0b110},{'H',4,0b0000},{'I',2,0b00},{'J',4,0b0111},
  {'K',3,0b101},{'L',4,0b0100},{'M',2,0b11},{'N',2,0b10},{'O',3,0b111},
  {'P',4,0b0110},{'Q',4,0b1101},{'R',3,0b010},{'S',3,0b000},{'T',1,0b1},
  {'U',3,0b001},{'V',4,0b0001},{'W',3,0b011},{'X',4,0b1001},{'Y',4,0b1011},
  {'Z',4,0b1100},
  {'0',5,0b11111},{'1',5,0b01111},{'2',5,0b00111},{'3',5,0b00011},
  {'4',5,0b00001},{'5',5,0b00000},{'6',5,0b10000},{'7',5,0b11000},
  {'8',5,0b11100},{'9',5,0b11110},
  {'/',5,0b10010},{'=',5,0b10001},{'?',6,0b001100},{'.',6,0b010101},
  {' ',0,0}
};

// s_act: 0=тишина, 1=точка (тон 0), 2=тире (тон 1 в DFCW или тон 0 в QRSS)
#define s_act ((uint8_t*)(g_mode_scratch + 0))
#define s_dur ((uint8_t*)(g_mode_scratch + QRSS_MAX_ELEMS))
#define s_chr ((uint8_t*)(g_mode_scratch + QRSS_MAX_ELEMS * 2))

static uint16_t s_total       = 0;
static uint16_t s_pos         = 0;
static uint64_t s_t_next      = 0;
static bool     s_finished    = true;
static char     s_msg[QRSS_MAX_MSG + 1];
static int16_t  s_printed_chr = -1;

static uint16_t qrss_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {
  (void)tones;
  uint16_t n = 0;
  uint8_t cur_ci = 0xFF;

  auto push = [&](uint8_t act, uint8_t dur) -> bool {
    if (n > 0 && s_act[n - 1] == 0 && act == 0) {
      uint16_t d = (uint16_t)s_dur[n - 1] + dur;
      if (d <= 255) { s_dur[n - 1] = (uint8_t)d; s_chr[n - 1] = cur_ci; return true; }
    }
    if (n >= QRSS_MAX_ELEMS || (buf_size && n >= buf_size)) return false;
    s_act[n] = act;
    s_dur[n] = dur;
    s_chr[n] = cur_ci;
    n++;
    return true;
  };

  push(0, 1);
  for (uint8_t i = 0; msg[i] && i < QRSS_MAX_MSG; i++) {
    cur_ci = i;
    char c = (char)toupper((unsigned char)msg[i]);
    const qrss_sym_t* sym = nullptr;
    for (uint8_t k = 0; k < sizeof(kQrssTab) / sizeof(kQrssTab[0]); k++) {
      if (kQrssTab[k].ch == c) { sym = &kQrssTab[k]; break; }
    }
    if (!sym) continue;
    if (sym->len == 0) { if (!push(0, 4)) break; continue; }
    for (uint8_t b = 0; b < sym->len; b++) {
      bool dash = (sym->bits >> (sym->len - 1 - b)) & 1u;
      if (!push(dash ? 2 : 1, dash ? 3 : 1)) goto done;
      if (!push(0, 1)) goto done;
    }
    if (!push(0, 2)) break;
  }
done:
  cur_ci = 0xFF;
  push(0, 1);
  return n;
}

static void qrss_start(uint64_t t0_us) {
  s_t_next = t0_us;
  s_pos = 0;
  s_printed_chr = -1;
  s_finished = (s_total == 0);
}

static bool qrss_service(void) {
  if (s_finished) return true;
  uint64_t now = time_us_64();
  uint64_t dot_us = (uint64_t)s_dot_sec * 1000000ULL;

  if (now < s_t_next) return true;
  if (s_pos >= s_total) {
    s_finished = true;
    vfo_key(false);
    led_tx(false);
    return true;
  }

  uint8_t ci = s_chr[s_pos];
  if (ci != 0xFF && (int16_t)ci != s_printed_chr) {
    s_printed_chr = (int16_t)ci;
    disp_putc(s_msg[ci]);
    gui_status_set_char((uint8_t)s_msg[ci], ci, (uint16_t)strlen(s_msg));
  }

  uint8_t a = s_act[s_pos];
  if (s_qrss_var == 2) {
    // FSKCW: ключ всё время замкнут, пауза = тон 0, точка/тире = тон 1
    if (!vfo_key(true) || !vfo_tone(a == 0 ? 0 : 1)) {
      diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR); return false;
    }
    led_tx(a != 0);
  } else if (a == 0) {
    vfo_key(false);
    led_tx(false);
  } else {
    if (!vfo_key(true)) { diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR); return false; }
    if (s_qrss_var == 1) {
      if (!vfo_tone(a == 2 ? 1 : 0)) { diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR); return false; }
    }
    led_tx(true);
  }

  disp_tx_slot_us(20000UL);
  s_t_next += (uint64_t)s_dur[s_pos] * dot_us;
  s_pos++;
  return true;
}

static void qrss_abort(void) { s_finished = true; vfo_key(false); led_tx(false); }
static bool qrss_is_finished(void) { return s_finished; }

bool qrss_load_message(const char* msg) {
  if (!msg || !*msg) return false;
  strncpy(s_msg, msg, QRSS_MAX_MSG);
  s_msg[QRSS_MAX_MSG] = 0;
  s_total = qrss_encode(s_msg, nullptr, 0);
  return s_total > 0;
}

static const Mode s_qrss = {
  .desc = qrss_desc, .encode = qrss_encode, .start = qrss_start,
  .service = qrss_service, .abort = qrss_abort, .is_finished = qrss_is_finished,
};

const Mode* mode_qrss(void) { return &s_qrss; }

