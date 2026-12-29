// ============================================================================
// src/modes/navtex.cpp — мода NAVTEX / SITOR-B (100 бод, 170 Гц, CCIR 476 FEC)
// Формат кадра: фазирование (ALPHA/REP) -> "ZCZC IA01\r\n<ТЕКСТ>\r\nNNNN"
// Каждый 7-битный символ (4 единицы + 3 нуля) передаётся дважды: DX и RX (+4 слота).
// ============================================================================

#include "mode_iface.h"
#include "navtex.h"
#include "../vfo/vfo_iface.h"
#include "../vfo/vfo.h"
#include "../diagnostics.h"
#include "../beacon_state.h"
#include "../disp/disp.h"
#include "../led.h"
#include "../ui/gui_status.h"
#include <ctype.h>
#include <string.h>

#define NVX_BAUD_US     10000UL    // 100 бод = 10 мс на бит
#define NVX_SHIFT_MHZ   170000ULL  // 170 Гц разнос
#define NVX_MAX_MSG     160
#define NVX_MAX_SYMS    (NVX_MAX_MSG * 4 + 80)
#define NVX_MAX_BITS    (NVX_MAX_SYMS * 7)

// Служебные 7-битные коды CCIR 476 (ровно 4 единицы в 7 битах)
#define CCIR_LTRS   0x5A
#define CCIR_FIGS   0x36
#define CCIR_ALPHA  0x0F
#define CCIR_REP    0x66
#define CCIR_SPACE  0x5C
#define CCIR_CR     0x78
#define CCIR_LF     0x6C

// Таблица кодов CCIR 476 для LTRS ('A'..'Z') и FIGS
static const uint8_t kCcirLtrs[26] = {
  0x47, 0x72, 0x1D, 0x53, 0x56, 0x1B, 0x35, 0x69, 0x4D, 0x17, 0x1E, 0x65, 0x39,
  0x59, 0x71, 0x2D, 0x2E, 0x55, 0x4B, 0x74, 0x4E, 0x3C, 0x27, 0x3A, 0x2B, 0x63
};

struct ccir_fig_t { char ch; uint8_t code; };
static const ccir_fig_t kCcirFigs[] = {
  {'-',0x47},{'?',0x72},{':',0x1D},{'3',0x56},{'8',0x4D},{'(',0x1E},{')',0x65},
  {'.',0x39},{',',0x59},{'9',0x71},{'0',0x2D},{'1',0x2E},{'4',0x55},{'\'',0x4B},
  {'5',0x74},{'7',0x4E},{'=',0x3C},{'2',0x27},{'/',0x3A},{'6',0x2B},{'+',0x63}
};

static const ModeDesc s_desc = {
  .id              = MODE_NAVTEX,
  .ntones          = 2,
  .step_mHz        = NVX_SHIFT_MHZ,
  .symbol_us       = NVX_BAUD_US,
  .narrowband      = true,
  .max_msg_len     = NVX_MAX_MSG,
  .base_offset_mHz = -85000LL,
};

static const ModeDesc* navtex_desc(void) { return &s_desc; }

#define s_bits     ((uint8_t*)(g_mode_scratch + 0))
#define s_bit_echo ((char*)(g_mode_scratch + NVX_MAX_BITS))

static uint16_t s_total    = 0;
static uint16_t s_pos      = 0;
static uint64_t s_t_next   = 0;
static bool     s_finished = true;

static uint16_t navtex_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {
  (void)tones; (void)buf_size;
  uint8_t* sym_stream = (uint8_t*)(g_mode_scratch + NVX_MAX_BITS + NVX_MAX_SYMS);
  char*    sym_char   = (char*)(g_mode_scratch + NVX_MAX_BITS + NVX_MAX_SYMS * 2);
  uint16_t ns = 0;

  auto push_ccir = [&](uint8_t code, char ec) {
    if (ns < NVX_MAX_SYMS) { sym_stream[ns] = code; sym_char[ns] = ec; ns++; }
  };

  // Фазирование SITOR-B (12 пар ALPHA / REP)
  for (int i = 0; i < 12; i++) { push_ccir(CCIR_ALPHA, 0); push_ccir(CCIR_REP, 0); }
  push_ccir(CCIR_LTRS, 0);

  // Обрамление NAVTEX: "ZCZC IA01\r\n" + msg + "\r\nNNNN\r\n"
  char full[NVX_MAX_MSG + 32];
  snprintf(full, sizeof(full), "ZCZC IA01\r\n%s\r\nNNNN\r\n", msg);

  bool in_figs = false;
  for (const char* p = full; *p; p++) {
    char c = (char)toupper((unsigned char)*p);
    if (c == ' ') { push_ccir(CCIR_SPACE, ' '); continue; }
    if (c == '\r') { push_ccir(CCIR_CR, 0); continue; }
    if (c == '\n') { push_ccir(CCIR_LF, ' '); continue; }
    if (c >= 'A' && c <= 'Z') {
      if (in_figs) { push_ccir(CCIR_LTRS, 0); in_figs = false; }
      push_ccir(kCcirLtrs[c - 'A'], c);
      continue;
    }
    for (uint8_t k = 0; k < sizeof(kCcirFigs) / sizeof(kCcirFigs[0]); k++) {
      if (kCcirFigs[k].ch == c) {
        if (!in_figs) { push_ccir(CCIR_FIGS, 0); in_figs = true; }
        push_ccir(kCcirFigs[k].code, c);
        break;
      }
    }
  }

  // Разнесение во времени FEC SITOR-B: DX в позиции 2*i, повтор RX через 5 слотов
  uint16_t fec_len = (ns + 3) * 2;
  if (fec_len > NVX_MAX_SYMS) fec_len = NVX_MAX_SYMS;
  uint8_t* fec_syms = (uint8_t*)(g_mode_scratch + NVX_MAX_BITS + NVX_MAX_SYMS * 3);
  char*    fec_echo = (char*)(g_mode_scratch + NVX_MAX_BITS + NVX_MAX_SYMS * 4);
  for (uint16_t i = 0; i < fec_len; i++) { fec_syms[i] = CCIR_ALPHA; fec_echo[i] = 0; }

  for (uint16_t i = 0; i < ns; i++) {
    uint16_t dx = i * 2;
    uint16_t rx = dx + 5;
    if (dx < fec_len) { fec_syms[dx] = sym_stream[i]; fec_echo[dx] = sym_char[i]; }
    if (rx < fec_len) { fec_syms[rx] = sym_stream[i]; }
  }

  // Распаковка в поток битов (LSB first, 1 = MARK (тон 1), 0 = SPACE (тон 0))
  uint16_t nb = 0;
  for (uint16_t i = 0; i < fec_len && nb + 7 <= NVX_MAX_BITS; i++) {
    uint8_t code = fec_syms[i];
    s_bit_echo[i] = fec_echo[i];
    for (uint8_t b = 0; b < 7; b++) {
      s_bits[nb++] = (code >> b) & 1u;
    }
  }
  return nb;
}

static void navtex_start(uint64_t t0_us) {
  s_t_next = t0_us;
  s_pos = 0;
  s_finished = (s_total == 0);
}

static bool navtex_service(void) {
  if (s_finished) return true;
  uint64_t now = time_us_64();
  if (now < s_t_next) return true;

  if (s_pos >= s_total) {
    s_finished = true;
    vfo_key(false);
    led_tx(false);
    return true;
  }

  if ((s_pos % 7u) == 0) {
    uint16_t si = s_pos / 7u;
    char ec = s_bit_echo[si];
    if (ec) {
      disp_putc(ec);
      gui_status_set_char((uint8_t)ec, si, s_total / 7u);
    }
  }

  uint8_t t = s_bits[s_pos];
  if (!vfo_tone(t)) { diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR); return false; }
  led_tx(t != 0);
  s_t_next += NVX_BAUD_US;
  s_pos++;
  return true;
}

static void navtex_abort(void) { s_finished = true; vfo_key(false); led_tx(false); }
static bool navtex_is_finished(void) { return s_finished; }

bool navtex_load_message(const char* msg) {
  if (!msg || !*msg) return false;
  s_total = navtex_encode(msg, nullptr, 0);
  return s_total > 0;
}

static const Mode s_navtex = {
  .desc = navtex_desc, .encode = navtex_encode, .start = navtex_start,
  .service = navtex_service, .abort = navtex_abort, .is_finished = navtex_is_finished,
};

const Mode* mode_navtex(void) { return &s_navtex; }

