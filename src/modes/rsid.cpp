// ============================================================================  
// rsid.cpp — RSID-маркер: 16 тонов, шаг 11025/512 Гц, 15 символов по 512/11025 с  
// Код мода → 2 символа данных + 13 паритетных (RS over GF(16)).  
// Частота задачи = базовая; тоны 0..15 вверх от base_offset.  
// ============================================================================  
  
#include "mode_iface.h"  
#include "rsid.h"  
#include "../vfo/vfo_iface.h"  
#include "../vfo/vfo.h"  
#include "../diagnostics.h"  
#include "../beacon_state.h"  
  
extern void vfo_si5351_set_deadline(uint64_t t_boundary_us);  
  
#define RSID_NTONES     16  
#define RSID_STEP_MHZ   21533ULL    // 11025/512 = 21.5332 Гц  
#define RSID_SYMBOL_US  46440UL     // 512/11025 с ≈ 46.44 мс  
#define RSID_NSYMS      15  
  
// ----------------------------------------------------------------------------  
static uint8_t  s_tones[RSID_NSYMS];  
static uint16_t s_total;  
static uint16_t s_pos;  
static uint64_t s_t0;  
static bool     s_finished;  
  
// ----------------------------------------------------------------------------  
// GF(16), примитивный полином x^4+x+1 (0x13)  
// ----------------------------------------------------------------------------  
static uint8_t gf_mul(uint8_t a, uint8_t b) {  
  uint8_t r = 0;  
  while (b) { if (b & 1) r ^= a; a = (a << 1) ^ ((a & 8) ? 0x13 : 0); b >>= 1; }  
  return r;  
}  
  
// ----------------------------------------------------------------------------  
// Кодирование: code → 15 символов RSID.  
// Структура по спецификации F6CTE: символ 0 = code>>4? — VERIFY:  
// сверить с RP2040_radiomodem/src/rsid или fldigi rsid.cxx Encode().  
// Ниже — каноническая схема: data = {code & 0xF, code >> 4}, 13 паритетных  
// через систематический RS(15,2) с генератором g(x)=П(x-α^i), i=1..13.  
// ----------------------------------------------------------------------------  
static uint16_t rsid_encode(uint8_t code, uint8_t* tones, uint16_t buf_size) {  
  if (buf_size < RSID_NSYMS) return 0;  
  
  uint8_t data[2] = { (uint8_t)(code & 0xF), (uint8_t)(code >> 4) };  
  uint8_t par[13] = {0};  
  
  // VERIFY: коэффициенты генератора — скопировать из референса.  
  // Здесь: деление на g(x) с корнями α^1..α^13 — стандартная схема.  
  static const uint8_t g[14] = { /* VERIFY: 14 коэффициентов из rsid.cxx */ };  
  (void)g;  
  
  for (int i = 0; i < 2; i++) {  
    uint8_t fb = data[i] ^ par[0];  
    memmove(par, par + 1, 12);  
    par[12] = 0;  
    if (fb) for (int j = 0; j < 13; j++) par[j] ^= gf_mul(fb, g[j + 1]);  
  }  
  
  tones[0] = data[0];  
  tones[1] = data[1];  
  memcpy(tones + 2, par, 13);  
  return RSID_NSYMS;  
}  
  
// ----------------------------------------------------------------------------  
static const ModeDesc s_desc = {  
  .id              = MODE_RSID,  
  .ntones          = RSID_NTONES,  
  .step_mHz        = RSID_STEP_MHZ,  
  .symbol_us       = RSID_SYMBOL_US,  
  .narrowband      = true,  
  .max_msg_len     = 0,  
  .base_offset_mHz = 0,  
};  
  
static const ModeDesc* rsid_desc(void) { return &s_desc; }  
  
static void rsid_start(uint64_t t0_us) {  
  s_t0 = t0_us; s_pos = 0; s_finished = (s_total == 0);  
}  
  
static bool rsid_service(void) {  
  if (s_finished) return true;  
  uint64_t now = time_us_64();  
  
  while (s_pos < s_total) {  
    uint64_t t_slot = s_t0 + (uint64_t)s_pos * RSID_SYMBOL_US;  
    if (now < t_slot + RSID_SYMBOL_US / 2) break;  
    s_pos++;  
  }  
  if (s_pos >= s_total) { s_finished = true; return true; }  
  
  uint64_t t_slot = s_t0 + (uint64_t)s_pos * RSID_SYMBOL_US;  
  if (now < t_slot) return true;  
  
  if (vfo_active_backend() == VFO_BACKEND_SI5351)  
    vfo_si5351_set_deadline(t_slot + RSID_SYMBOL_US);  
  
  if (!vfo_tone(s_tones[s_pos])) {  
    diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);  
    return false;  
  }  
  s_pos++;  
  if (s_pos >= s_total) s_finished = true;  
  return true;  
}  
  
static void rsid_abort(void) { s_finished = true; }  
static bool rsid_is_finished(void) { return s_finished; }  
  
bool rsid_load_code(uint8_t code) {  
  s_total = rsid_encode(code, s_tones, sizeof(s_tones));  
  return s_total > 0;  
}  
  
static const Mode s_rsid = {  
  .desc = rsid_desc, .encode = nullptr, .start = rsid_start,  
  .service = rsid_service, .abort = rsid_abort, .is_finished = rsid_is_finished,  
};  
  
const Mode* mode_rsid(void) { return &s_rsid; }
