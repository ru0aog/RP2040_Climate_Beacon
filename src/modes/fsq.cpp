// ============================================================================
// src/modes/fsq.cpp — мода FSQ-4.5 (33 тона, 8.789 Гц, 256 мс, fsq_varicode,
// IFK+ +1, кадр " \n<CALL>:текст\n ", RSID 114). Неблокирующий Mode-контракт.
// Порт из thor_modem.cpp (RP2040_beacon).
// ============================================================================

#include "mode_iface.h"
#include "fsq.h"
#include "mfsk_engine.h"
#include "../vfo/vfo_iface.h"
#include "../vfo/vfo.h"
#include "../diagnostics.h"
#include "../beacon_state.h"
#include "../disp/disp.h"
#include "../led.h"
#include "../ui/gui_status.h"
#include "../storage/config_parser.h"   // tx_cfg.callsign

// ----------------------------------------------------------------------------
// Параметры FSQ-4.5
// ----------------------------------------------------------------------------
#define FSQ_NUMTONES      33
#define FSQ_STEP_MHZ      8789ULL        // 3*12000/4096 = 8.7890625 Гц = 8789 мГц
#define FSQ_SYMBOL_US     256000UL
#define FSQ_MAX_MSG       128

static ModeDesc s_desc = {
  .id              = MODE_FSQ,
  .ntones          = FSQ_NUMTONES,
  .step_mHz        = FSQ_STEP_MHZ,
  .symbol_us       = FSQ_SYMBOL_US,
  .narrowband      = true,          // дизер выключен (как mfsk_tx_begin в оригинале)
  .max_msg_len     = FSQ_MAX_MSG,
  .base_offset_mHz = -140625,       // -16 * 8.7890625 Гц — центр полосы
};

void fsq_set_submode(uint32_t submode) {
  switch (submode) {
    case 15: s_desc.symbol_us = 682667UL; break; // FSQ-1.5 (8192 / 12000)
    case 20: s_desc.symbol_us = 512000UL; break; // FSQ-2.0 (6144 / 12000)
    case 30: s_desc.symbol_us = 341333UL; break; // FSQ-3.0 (4096 / 12000)
    case 60: s_desc.symbol_us = 170667UL; break; // FSQ-6.0 (2048 / 12000)
    case 45:
    default: s_desc.symbol_us = 256000UL; break; // FSQ-4.5 (3072 / 12000)
  }
}

static const ModeDesc* fsq_desc(void) { return &s_desc; }

// ----------------------------------------------------------------------------
// Состояние сеанса
// ----------------------------------------------------------------------------
#define FSQ_MAX_TONES     (FSQ_MAX_MSG * 4 + 80)
#define s_tones   ((uint8_t*)(g_mode_scratch + 0))
#define s_tone_ci ((uint8_t*)(g_mode_scratch + FSQ_MAX_TONES))
static uint16_t s_total;
static uint16_t s_pos;
static uint64_t s_t0;
static bool     s_finished;
static uint8_t  s_prevtone;
static uint16_t s_msg_cp[FSQ_MAX_MSG + 1];
static uint8_t  s_cur_ci;
static uint8_t  s_printed_ci;

// ----------------------------------------------------------------------------
// FSQ varicode (вербатим из thor_modem.cpp / fsq_varicode.cxx)
// fsq_varicode[256][2]: sym1 всегда, sym2 — только если > 28.
// ----------------------------------------------------------------------------
const uint8_t fsq_varicode[256][2] = {
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   //   0..  7
  {27,31}, { 0, 0}, {28, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   //   8.. 15
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   //  16.. 23
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   //  24.. 31
  { 0, 0}, {11,30}, {12,30}, {13,30}, {14,30}, {15,30}, {16,30}, {17,30},   //  32.. 39
  {18,30}, {19,30}, {20,30}, {21,30}, {27,29}, {22,30}, {27, 0}, {23,30},   //  40.. 47
  {10,30}, { 1,30}, { 2,30}, { 3,30}, { 4,30}, { 5,30}, { 6,30}, { 7,30},   //  48.. 55
  { 8,30}, { 9,30}, {24,30}, {25,30}, {26,30}, { 0,31}, {27,30}, {28,29},   //  56.. 63
  { 0,29}, { 1,29}, { 2,29}, { 3,29}, { 4,29}, { 5,29}, { 6,29}, { 7,29},   //  64.. 71
  { 8,29}, { 9,29}, {10,29}, {11,29}, {12,29}, {13,29}, {14,29}, {15,29},   //  72.. 79
  {16,29}, {17,29}, {18,29}, {19,29}, {20,29}, {21,29}, {22,29}, {23,29},   //  80.. 87
  {24,29}, {25,29}, {26,29}, { 1,31}, { 2,31}, { 3,31}, { 4,31}, { 5,31},   //  88.. 95
  { 9,31}, { 1, 0}, { 2, 0}, { 3, 0}, { 4, 0}, { 5, 0}, { 6, 0}, { 7, 0},   //  96..103
  { 8, 0}, { 9, 0}, {10, 0}, {11, 0}, {12, 0}, {13, 0}, {14, 0}, {15, 0},   // 104..111
  {16, 0}, {17, 0}, {18, 0}, {19, 0}, {20, 0}, {21, 0}, {22, 0}, {23, 0},   // 112..119
  {24, 0}, {25, 0}, {26, 0}, { 6,31}, { 7,31}, { 8,31}, { 0,30}, {28,31},   // 120..127
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   // 128..135
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   // 136..143
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   // 144..151
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   // 152..159
  { 0, 0}, { 0, 0}, { 0, 0}, {14,31}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   // 160..167
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   // 168..175
  {12,31}, {10,31}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   // 176..183
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   // 184..191
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   // 192..199
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   // 200..207
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, {13,31},   // 208..215
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   // 216..223
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   // 224..231
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   // 232..239
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, {11,31},   // 240..247
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},   // 248..255
};

// ----------------------------------------------------------------------------
// IFK+ +1: тон = (prev + sym + 1) % 33
// ----------------------------------------------------------------------------
static bool fsq_emit_sym(uint8_t sym, uint8_t* out, uint16_t* n) {
  uint8_t tone = (uint8_t)((s_prevtone + sym + 1) % FSQ_NUMTONES);
  s_prevtone = tone;
  if (*n < FSQ_MAX_TONES) {
    s_tone_ci[*n] = s_cur_ci;
    out[(*n)++] = tone;
  }
  return true;
}

// fsq::send_char: 0 -> idle (28,30); иначе sym1, и sym2 только если > 28
static bool fsq_send_char(uint8_t c, uint8_t* out, uint16_t* n) {
  if (c == 0) return fsq_emit_sym(28, out, n) && fsq_emit_sym(30, out, n);
  uint8_t sym1 = fsq_varicode[c][0];
  uint8_t sym2 = fsq_varicode[c][1];
  if (!fsq_emit_sym(sym1, out, n)) return false;
  if (sym2 > 28 && !fsq_emit_sym(sym2, out, n)) return false;
  return true;
}

static bool fsq_send_cstr(const char* s, uint8_t* out, uint16_t* n) {
  while (*s) if (!fsq_send_char((uint8_t)*s++, out, n)) return false;
  return true;
}

// ----------------------------------------------------------------------------
// Кодирование: кадр " " + "\n" + <CALL> + ":" + текст + "\n "
// ----------------------------------------------------------------------------
static uint16_t fsq_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {
  (void)tones; (void)buf_size;
  s_total = 0;
  s_prevtone = 0;
  s_msg_cp[0] = 0;
  s_cur_ci = 0;

  uint16_t n = 0;
  uint8_t* const out = (uint8_t*)(g_mode_scratch + FSQ_MAX_TONES * 2);

  // Опорный начальный тон 0 + idle для синхронизации prev_symbol/prev_nibble в FLDIGI
  s_tone_ci[n] = 0;
  out[n++] = 0;
  if (!fsq_send_char(0, out, &n)) return 0;

  // BOT по fldigi fsq.cxx: " " + FSQBOL (" \n") + <CALL> + ":"
  if (!fsq_send_cstr("  \n", out, &n)) return 0;
  if (!fsq_send_cstr(tx_cfg.callsign.c_str(), out, &n)) return 0;
  if (!fsq_send_char(':', out, &n)) return 0;

  // Текст (CR пропускаем — в fsq_varicode его нет)
  uint8_t cp_cnt = 1;
  for (const char* p = msg; *p; ) {
    uint8_t c = (uint8_t)*p++;
    if (c == '\r') continue;
    uint16_t ucp = c;
    if ((c == 0xD0 || c == 0xD1) && *p) {
      uint8_t c2 = (uint8_t)*p++;
      ucp = ((uint16_t)(c & 0x1F) << 6) | (c2 & 0x3F);
      if (cp_cnt <= FSQ_MAX_MSG) {
        s_msg_cp[cp_cnt] = ucp;
        s_cur_ci = cp_cnt++;
      }
      if (!fsq_send_char(c, out, &n)) return 0;
      if (!fsq_send_char(c2, out, &n)) return 0;
    } else {
      if (cp_cnt <= FSQ_MAX_MSG) {
        s_msg_cp[cp_cnt] = ucp;
        s_cur_ci = cp_cnt++;
      }
      if (!fsq_send_char(c, out, &n)) return 0;
    }
  }

  s_cur_ci = 0;
  // EOL: "\n " + завершающий idle (выталкивает последний символ из буфера FLDIGI)
  if (!fsq_send_cstr("\n ", out, &n)) return 0;
  if (!fsq_send_char(0, out, &n)) return 0;

  // Копия в s_tones
  for (uint16_t i = 0; i < n; i++) {
    if (s_total >= FSQ_MAX_TONES) return 0;
    s_tones[s_total++] = out[i];
  }
  return s_total;
}

// ----------------------------------------------------------------------------
// Сервис: выдать тон по абсолютному расписанию
// ----------------------------------------------------------------------------
static bool fsq_service(void) {
  if (s_finished) return true;

  uint64_t now = time_us_64();
  uint64_t t_slot = s_t0 + (uint64_t)s_pos * s_desc.symbol_us;

  if (now < t_slot) return true;

  // Последний тон уже выдержан полный интервал.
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
  uint16_t cp = (ci != s_printed_ci) ? s_msg_cp[ci] : 0;
  s_printed_ci = ci;
  if (cp) disp_put_cp(cp);
  disp_tx_slot_us(s_desc.symbol_us);
  gui_status_set_char(cp, s_pos, s_total);
  led_tx(true);
  s_pos++;

  return true;
}

static void fsq_start(uint64_t t0_us) {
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

  // Первый тон уже установлен (опорный тон 0, s_tone_ci[0] == 0).
  s_printed_ci = 0;
  gui_status_set_char(0, 0, s_total);
  s_pos = 1;
  led_tx(true);
}

static void fsq_abort(void) {
  s_finished = true;
  vfo_key(false);
  led_tx(false);
  if (Serial) Serial.println(F("\" (abort)"));
}

static bool fsq_is_finished(void) { return s_finished; }

bool fsq_load_message(const char* msg) {
  if (!msg || !*msg) return false;
  return fsq_encode(msg, nullptr, 0) > 0;
}

static const Mode s_fsq = {
  .desc        = fsq_desc,
  .encode      = fsq_encode,
  .start       = fsq_start,
  .service     = fsq_service,
  .abort       = fsq_abort,
  .is_finished = fsq_is_finished,
};

const Mode* mode_fsq(void) { return &s_fsq; }

