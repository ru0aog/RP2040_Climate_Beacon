// ============================================================================
// src/modes/wspr.cpp — мода WSPR-2 (K1JT Weak Signal Propagation Reporter)
// 4-FSK, шаг 12000/8192 = 1.46484375 Гц (1465 мГц), символ 8192/12000 = 682667 мкс,
// 162 символа (~110.6 с), K=32 r=1/2 FEC + битреверсивный перемежитель + SYNC.
// ============================================================================

#include "mode_iface.h"
#include "wspr.h"
#include "../vfo/vfo_iface.h"
#include "../vfo/vfo.h"
#include "../diagnostics.h"
#include "../beacon_state.h"
#include "../disp/disp.h"
#include "../led.h"
#include "../rtc.h"
#include "../ui/gui_status.h"
#include "../storage/config_parser.h"
#include "../gps/gps.h"
#include <ctype.h>
#include <string.h>

#define WSPR_NTONES       4
#define WSPR_STEP_MHZ     1465ULL        // 12000 / 8192 = 1.46484375 Гц
#define WSPR_SYMBOL_US    682667UL       // 8192 / 12000 с
#define WSPR_NSYMS        162

static const ModeDesc s_desc = {
  .id              = MODE_WSPR,
  .ntones          = WSPR_NTONES,
  .step_mHz        = WSPR_STEP_MHZ,
  .symbol_us       = WSPR_SYMBOL_US,
  .narrowband      = false,              // MASH-дизер нужен для субгерцового шага 1.465 Гц
  .max_msg_len     = 32,
  .base_offset_mHz = -2197LL,            // -1.5 * 1.46484375 Гц (центр 4-FSK полосы)
};

static const ModeDesc* wspr_desc(void) { return &s_desc; }

// Синхровектор WSPR (162 бита)
static const uint8_t kWsprSync[WSPR_NSYMS] = {
  1,1,0,0,0,0,0,0,1,0,0,0,1,1,1,0,0,0,1,0,0,1,0,1,1,1,1,0,0,0,0,0,
  0,0,1,0,0,1,0,1,0,0,0,0,0,0,1,0,1,1,0,0,1,1,0,1,0,0,0,1,1,0,1,0,
  0,0,0,1,1,0,1,0,1,0,1,0,1,0,0,1,0,0,1,0,1,1,0,0,0,1,1,0,1,0,1,0,
  0,0,1,0,0,0,0,0,1,0,0,1,0,0,1,1,1,0,1,1,0,0,1,1,0,1,0,0,0,1,1,1,
  0,0,0,0,0,1,0,1,0,0,1,1,0,0,0,0,0,0,0,1,1,0,1,0,1,1,0,0,0,1,1,0,
  0,0
};

#define s_tones ((uint8_t*)(g_mode_scratch + 0))
static uint16_t s_total      = 0;
static uint16_t s_pos        = 0;
static uint64_t s_t0         = 0;
static bool     s_finished   = true;
static bool     s_wait_even  = false;
static char     s_info_str[28];

// Кодирование символа позывного WSPR ('0'..'9' -> 0..9, 'A'..'Z' -> 10..35, ' ' -> 36)
static int wspr_char_code(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'z') c = (char)(c - 32);
  if (c >= 'A' && c <= 'Z') return 10 + (c - 'A');
  if (c == ' ') return 36;
  return -1;
}

// Упаковка стандартного позывного (1..6 симв., 3-й символ после выравнивания — цифра) в 28 бит
static bool wspr_pack_call(const char* raw_call, uint32_t* out_n) {
  if (!raw_call || !*raw_call) return false;
  char clean[16];
  size_t k = 0;
  for (const char* p = raw_call; *p && k < sizeof(clean) - 1; p++) {
    if (*p == '/' || *p == ' ') break; // отсекаем /B, /P и пробелы
    clean[k++] = (char)toupper((unsigned char)*p);
  }
  clean[k] = 0;
  if (k < 3 || k > 6) return false;

  // Находим позицию единственной/последней цифры в первых 3 символах (индекс 1 или 2)
  int dig_pos = -1;
  for (int i = 0; i < (int)k && i < 3; i++) {
    if (clean[i] >= '0' && clean[i] <= '9') dig_pos = i;
  }
  if (dig_pos < 1) return false;

  char c6[6] = { ' ', ' ', ' ', ' ', ' ', ' ' };
  int shift = (dig_pos == 1) ? 1 : 0; // если цифра на 2-й позиции (K1JT), сдвигаем вправо на 1
  if ((int)k + shift > 6) return false;
  for (int i = 0; i < (int)k; i++) c6[i + shift] = clean[i];

  int v[6];
  for (int i = 0; i < 6; i++) {
    v[i] = wspr_char_code(c6[i]);
    if (v[i] < 0) return false;
  }
  if (v[2] > 9) return false;          // 3-й символ обязан быть цифрой 0..9
  if (v[3] < 10 || v[4] < 10 || v[5] < 10) return false; // 4..6 — буквы или пробел (36)

  uint32_t n = (uint32_t)v[0];
  n = n * 36u + (uint32_t)v[1];
  n = n * 10u + (uint32_t)v[2];
  n = n * 27u + (uint32_t)(v[3] - 10);
  n = n * 27u + (uint32_t)(v[4] - 10);
  n = n * 27u + (uint32_t)(v[5] - 10);
  *out_n = n;
  return true;
}

// Упаковка 4-значного Maidenhead локатора + мощности (0..60 дБм) в 22 бита
static bool wspr_pack_grid_pwr(const char* grid4, uint8_t pwr_dbm, uint32_t* out_m) {
  if (!grid4 || strlen(grid4) < 4) return false;
  char g[4];
  for (int i = 0; i < 4; i++) g[i] = (char)toupper((unsigned char)grid4[i]);
  if (g[0] < 'A' || g[0] > 'R' || g[1] < 'A' || g[1] > 'R') return false;
  if (g[2] < '0' || g[2] > '9' || g[3] < '0' || g[3] > '9') return false;

  // Округление мощности к ближайшему разрешённому значению WSPR (0, 3, 7, 10, ..., 60)
  static const uint8_t kValidPwr[19] = {
    0, 3, 7, 10, 13, 17, 20, 23, 27, 30, 33, 37, 40, 43, 47, 50, 53, 57, 60
  };
  if (pwr_dbm > 60) pwr_dbm = 60;
  uint8_t best_p = 20;
  int best_diff = 999;
  for (uint8_t i = 0; i < 19; i++) {
    int d = abs((int)pwr_dbm - (int)kValidPwr[i]);
    if (d < best_diff) { best_diff = d; best_p = kValidPwr[i]; }
  }

  uint32_t m1 = (179u - 10u * (uint32_t)(g[0] - 'A') - (uint32_t)(g[2] - '0')) * 180u
              + 10u * (uint32_t)(g[1] - 'A') + (uint32_t)(g[3] - '0');
  *out_m = m1 * 128u + (uint32_t)best_p + 64u;
  return true;
}

static uint8_t wspr_bit_reverse8(uint8_t x) {
  uint8_t r = 0;
  for (int i = 0; i < 8; i++) {
    r = (uint8_t)((r << 1) | (x & 1u));
    x >>= 1;
  }
  return r;
}

static void wspr_build_symbols(uint32_t n_call, uint32_t m_grid_pwr, uint8_t* out_tones) {
  // 11 байт (88 бит): 28 бит N + 22 бита M + 31 нулевой бит (хвост K=32) + 7 нулей
  uint8_t c[11] = {0};
  c[0] = (uint8_t)(n_call >> 20);
  c[1] = (uint8_t)(n_call >> 12);
  c[2] = (uint8_t)(n_call >> 4);
  c[3] = (uint8_t)(((n_call & 0x0Fu) << 4) | ((m_grid_pwr >> 18) & 0x0Fu));
  c[4] = (uint8_t)(m_grid_pwr >> 10);
  c[5] = (uint8_t)(m_grid_pwr >> 2);
  c[6] = (uint8_t)((m_grid_pwr & 0x03u) << 6);

  // Свёрточный энкодер K=32, r=1/2 (162 бита)
  uint8_t sym[WSPR_NSYMS];
  uint32_t reg0 = 0, reg1 = 0;
  uint16_t k = 0;
  for (int i = 0; i < 11 && k < WSPR_NSYMS; i++) {
    for (int b = 7; b >= 0 && k < WSPR_NSYMS; b--) {
      uint32_t bit = (c[i] >> b) & 1u;
      reg0 = (reg0 << 1) | bit;
      reg1 = (reg1 << 1) | bit;
      sym[k++] = (uint8_t)__builtin_parityl(reg0 & 0xF2D05351UL);
      sym[k++] = (uint8_t)__builtin_parityl(reg1 & 0xE4613C47UL);
    }
  }

  // Битреверсивный перемежитель (162 элемента) + наложение синхровектора
  uint8_t p = 0;
  for (uint16_t i = 0; i < 256 && p < WSPR_NSYMS; i++) {
    uint8_t j = wspr_bit_reverse8((uint8_t)i);
    if (j < WSPR_NSYMS) {
      out_tones[j] = (uint8_t)(kWsprSync[j] + 2u * sym[p]);
      p++;
    }
  }
}

bool wspr_load_message(const char* callsign, const char* grid4, uint8_t power_dbm, bool wait_even) {
  const char* call = (callsign && *callsign) ? callsign : tx_cfg.callsign.c_str();
  const char* loc  = (grid4 && strlen(grid4) >= 4) ? grid4
                   : (gps_has_fix() ? gps_locator_str() : tx_cfg.qth.c_str());

  uint32_t n_call = 0, m_gp = 0;
  if (!wspr_pack_call(call, &n_call)) {
    if (Serial) Serial.printf("[WSPR] invalid callsign '%s'\n", call ? call : "");
    return false;
  }
  if (!wspr_pack_grid_pwr(loc, power_dbm, &m_gp)) {
    if (Serial) Serial.printf("[WSPR] invalid locator '%s'\n", loc ? loc : "");
    return false;
  }

  wspr_build_symbols(n_call, m_gp, s_tones);
  s_total     = WSPR_NSYMS;
  s_wait_even = wait_even;
  uint8_t actual_pwr = (uint8_t)((m_gp - 64u) % 128u);
  snprintf(s_info_str, sizeof(s_info_str), "%s %.4s %udBm", call, loc, (unsigned)actual_pwr);
  if (Serial) Serial.printf("[WSPR] ready: %s (162 syms, wait_even=%d)\n", s_info_str, (int)wait_even);
  return true;
}

static uint16_t wspr_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {
  (void)msg;
  if (!wspr_load_message(tx_cfg.callsign.c_str(), nullptr, 20, false)) return 0;
  if (tones && buf_size >= WSPR_NSYMS) memcpy(tones, s_tones, WSPR_NSYMS);
  return WSPR_NSYMS;
}

static void wspr_start(uint64_t t0_us) {
  s_pos      = 0;
  s_finished = (s_total == 0);
  s_t0       = t0_us;

  // Если включено выравнивание по чётной минуте UTC и часы валидны — сдвигаем s_t0 на :00 чётной минуты
  if (!s_finished && s_wait_even) {
    uint16_t y; uint8_t mo, d, h, mi, sec, wd;
    if (rtc_get_datetime(&y, &mo, &d, &h, &mi, &sec, &wd)) {
      uint32_t rem_s = ((mi % 2u) == 0 && sec == 0) ? 0u
                     : ((mi % 2u) == 0 ? (120u - sec) : (60u - sec));
      if (rem_s > 0 && rem_s <= 119u) {
        s_t0 = t0_us + (uint64_t)rem_s * 1000000ULL;
        gui_status_set_wait(rem_s);
        if (Serial) Serial.printf("[WSPR] ожидание чётной минуты UTC: %02lu:%02lu...\n",
                                  (unsigned long)(rem_s / 60u), (unsigned long)(rem_s % 60u));
      }
    }
  }

  if (!s_finished) {
    for (const char* p = s_info_str; *p; p++) disp_putc(*p);
    if (s_t0 <= t0_us) gui_status_set_char(0, 0, s_total);
  }
}

static bool wspr_service(void) {
  if (s_finished) return true;
  uint64_t now = time_us_64();

  // Ожидание начала чётной минуты (если s_t0 в будущем) — несущую на это время гасим
  if (now < s_t0) {
    if (s_pos == 0 && vfo_is_keyed()) {
      vfo_key(false);
      led_tx(false);
    }
    uint32_t rem = (uint32_t)((s_t0 - now + 999999ULL) / 1000000ULL);
    gui_status_set_wait(rem);
    return true;
  }

  uint64_t t_slot = s_t0 + (uint64_t)s_pos * WSPR_SYMBOL_US;
  if (now < t_slot) return true;

  if (s_pos >= s_total) {
    s_finished = true;
    vfo_key(false);
    led_tx(false);
    if (Serial) Serial.println(F("[WSPR] TX complete"));
    return true;
  }

  if (s_pos == 0) {
    if (gui_status_wait_sec() > 0) {
      gui_status_set_wait(0);
      if (Serial) Serial.println(F("[WSPR] TX start"));
    }
    if (!vfo_is_keyed()) {
      if (!vfo_key(true)) {
        diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);
        return false;
      }
    }
  }

  if (!vfo_tone(s_tones[s_pos])) {
    diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);
    s_finished = true;
    vfo_key(false);
    led_tx(false);
    return false;
  }

  disp_tx_slot_us(WSPR_SYMBOL_US);
  gui_status_set_char(0, s_pos, s_total);
  led_tx(true);
  s_pos++;
  return true;
}

static void wspr_abort(void) {
  s_finished = true;
  vfo_key(false);
  led_tx(false);
  if (Serial) Serial.println(F("[WSPR] TX aborted"));
}

static bool wspr_is_finished(void) { return s_finished; }

static const Mode s_wspr = {
  .desc        = wspr_desc,
  .encode      = wspr_encode,
  .start       = wspr_start,
  .service     = wspr_service,
  .abort       = wspr_abort,
  .is_finished = wspr_is_finished,
};

const Mode* mode_wspr(void) { return &s_wspr; }

