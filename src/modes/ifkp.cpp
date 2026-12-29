// ============================================================================
// src/modes/ifkp.cpp — мода IFKP (33 тона, 11.697 Гц, 500 мс, инкрементальный
// сдвиг (current_tone + delta) % 33, транслитерация кириллицы, RSID 1171).
// Неблокирующий Mode-контракт. Порт из ifkp_modem.cpp (RP2040_beacon).
// ============================================================================

#include "mode_iface.h"
#include "ifkp.h"
#include "../vfo/vfo_iface.h"
#include "../vfo/vfo.h"
#include "../diagnostics.h"
#include "../beacon_state.h"
#include "../disp/disp.h"
#include "../led.h"
#include "../ui/gui_status.h"

// ----------------------------------------------------------------------------
// Параметры IFKP
// ----------------------------------------------------------------------------
#define IFKP_NUMTONES      33
#define IFKP_STEP_MHZ      11719ULL      // 3 * 16000 / 4096 = 11.71875 Гц (fldigi ifkp.h)
#define IFKP_SYMBOL_US     256000UL      // 256 мс, 4096 отсчётов при 16 кГц
#define IFKP_MAX_MSG       128           // максимальная длина UTF-8 строки в байтах

static ModeDesc s_desc = {
  .id              = MODE_IFKP,
  .ntones          = IFKP_NUMTONES,
  .step_mHz        = IFKP_STEP_MHZ,
  .symbol_us       = IFKP_SYMBOL_US,
  .narrowband      = false,         // MASH нужен для точного шага 11.719 Гц на ВЧ
  .max_msg_len     = IFKP_MAX_MSG,
  .base_offset_mHz = -187500,       // -16 * 11.71875 Гц — центр полосы
};

void ifkp_set_submode(uint32_t submode) {
  switch (submode) {
    case 5:  s_desc.symbol_us = 512000UL; break; // IFKP 0.5
    case 20: s_desc.symbol_us = 128000UL; break; // IFKP 2.0
    case 10:
    default: s_desc.symbol_us = 256000UL; break; // IFKP 1.0
  }
}

static const ModeDesc* ifkp_desc(void) { return &s_desc; }

// ----------------------------------------------------------------------------
// Состояние сеанса
// ----------------------------------------------------------------------------
#define IFKP_MAX_TONES     (IFKP_MAX_MSG * 4 + 16)
#define s_tones   ((uint8_t*)(g_mode_scratch + 0))
#define s_tone_ci ((uint8_t*)(g_mode_scratch + IFKP_MAX_TONES))
static uint16_t s_total;
static uint16_t s_pos;
static uint64_t s_t0;
static bool     s_finished;
static uint8_t  s_current_tone;
static uint16_t s_msg_cp[IFKP_MAX_MSG + 1];
static uint8_t  s_cur_ci;
static uint8_t  s_printed_ci;

// ----------------------------------------------------------------------------
// Транслитерация UTF-8 кириллицы в ASCII-эквиваленты IFKP
// (вербатим из ifkp_modem.cpp, trans_utf8_to_ifkp_char)
// ----------------------------------------------------------------------------
static char trans_utf8_to_ifkp_char(uint16_t utf8_char) {
  if (utf8_char <= 0x7F) return (char)utf8_char;

  switch (utf8_char) {
    case 0xD090: case 0xD0B0: return 'A';
    case 0xD091: case 0xD0B1: return 'B';
    case 0xD092: case 0xD0B2: return 'W';
    case 0xD093: case 0xD0B3: return 'G';
    case 0xD094: case 0xD0B4: return 'D';
    case 0xD095: case 0xD0B5:
    case 0xD081: case 0xD191: return 'E';
    case 0xD096: case 0xD0B6: return 'V';
    case 0xD097: case 0xD0B7: return 'Z';
    case 0xD098: case 0xD0B8: return 'I';
    case 0xD099: case 0xD0B9: return 'J';
    case 0xD09A: case 0xD0BA: return 'K';
    case 0xD09B: case 0xD0BB: return 'L';
    case 0xD09C: case 0xD0BC: return 'M';
    case 0xD09D: case 0xD0BD: return 'N';
    case 0xD09E: case 0xD0BE: return 'O';
    case 0xD09F: case 0xD0BF: return 'P';
    case 0xD0A0: case 0xD180: return 'R';
    case 0xD0A1: case 0xD181: return 'S';
    case 0xD0A2: case 0xD182: return 'T';
    case 0xD0A3: case 0xD183: return 'U';
    case 0xD0A4: case 0xD184: return 'F';
    case 0xD0A5: case 0xD185: return 'H';
    case 0xD0A6: case 0xD186: return 'C';
    case 0xD0A7: case 0xD187: return 'X';
    case 0xD0A8: case 0xD188: return 'Q';
    case 0xD0A9: case 0xD189: return 'Y';
    case 0xD0AB: case 0xD18B: return 'Y';
    case 0xD0AC: case 0xD18C:
    case 0xD0AA: case 0xD18A: return 'X';
    case 0xD0AD: case 0xD18D: return 'E';
    case 0xD0AE: case 0xD18E: return 'U';
    case 0xD0AF: case 0xD18F: return 'A';
    default: return ' ';
  }
}

// ----------------------------------------------------------------------------
// Оригинальная таблица varicode из fldigi/src/ifkp/ifkp_varicode.cxx
// ----------------------------------------------------------------------------
static const uint8_t ifkp_varicode[256][2] = {
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},
  {27,31}, { 0, 0}, {28,30}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},
  {28, 0}, {11,30}, {12,30}, {13,30}, {14,30}, {15,30}, {16,30}, {17,30},
  {18,30}, {19,30}, {20,30}, {21,30}, {27,29}, {22,30}, {27, 0}, {23,30},
  {10,30}, { 1,30}, { 2,30}, { 3,30}, { 4,30}, { 5,30}, { 6,30}, { 7,30},
  { 8,30}, { 9,30}, {24,30}, {25,30}, {26,30}, { 0,31}, {27,30}, {28,29},
  { 0,29}, { 1,29}, { 2,29}, { 3,29}, { 4,29}, { 5,29}, { 6,29}, { 7,29},
  { 8,29}, { 9,29}, {10,29}, {11,29}, {12,29}, {13,29}, {14,29}, {15,29},
  {16,29}, {17,29}, {18,29}, {19,29}, {20,29}, {21,29}, {22,29}, {23,29},
  {24,29}, {25,29}, {26,29}, { 1,31}, { 2,31}, { 3,31}, { 4,31}, { 5,31},
  { 9,31}, { 1, 0}, { 2, 0}, { 3, 0}, { 4, 0}, { 5, 0}, { 6, 0}, { 7, 0},
  { 8, 0}, { 9, 0}, {10, 0}, {11, 0}, {12, 0}, {13, 0}, {14, 0}, {15, 0},
  {16, 0}, {17, 0}, {18, 0}, {19, 0}, {20, 0}, {21, 0}, {22, 0}, {23, 0},
  {24, 0}, {25, 0}, {26, 0}, { 6,31}, { 7,31}, { 8,31}, { 0,30}, {28,31},
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},
  { 0, 0}, { 0, 0}, { 0, 0}, {14,31}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},
  {12,31}, {10,31}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, {13,31},
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0},
  { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, {11,31},
  {12,31}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}, { 0, 0}
};

// Инкрементальный сдвиг по fldigi ifkp::send_symbol(sym):
// tone = (prevtone + sym + IFKP_OFFSET) % 33, где IFKP_OFFSET = 1
static void ifkp_send_symbol(uint8_t sym, uint8_t* out, uint16_t* n) {
  s_current_tone = (uint8_t)((s_current_tone + sym + 1) % IFKP_NUMTONES);
  if (*n < IFKP_MAX_TONES) {
    s_tone_ci[*n] = s_cur_ci;
    out[(*n)++] = s_current_tone;
  }
}

// Кодирование символа по fldigi ifkp::send_char(ch)
static void ifkp_send_char(uint8_t c, uint8_t* out, uint16_t* n) {
  if (c == 0) {
    ifkp_send_symbol(0, out, n); // send_idle()
    return;
  }
  uint8_t sym1 = ifkp_varicode[c][0];
  uint8_t sym2 = ifkp_varicode[c][1];
  ifkp_send_symbol(sym1, out, n);
  if (sym2 > 28)
    ifkp_send_symbol(sym2, out, n);
}

// ----------------------------------------------------------------------------
// Кодирование: текст -> тоны (инкрементальный сдвиг)
// ----------------------------------------------------------------------------
static uint16_t ifkp_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {
  (void)tones;
  (void)buf_size;

  s_total = 0;
  s_current_tone = 0;

  if (!msg || !*msg) return 0;

  // Ограничиваем длину исходной UTF-8 строки.
  uint16_t msg_len = 0;
  while (msg_len <= IFKP_MAX_MSG && msg[msg_len] != '\0') {
    msg_len++;
  }

  if (msg_len == 0 || msg_len > IFKP_MAX_MSG) {
    return 0;
  }

  uint16_t n = 0;
  uint8_t* const out = (uint8_t*)(g_mode_scratch + IFKP_MAX_TONES * 2);
  uint8_t cp_cnt = 1;
  s_msg_cp[0] = 0;
  s_cur_ci = 0;

  // Опорный начальный тон 0 + два idle (send_char(0)) как в fldigi ifkp::tx_process()
  s_tone_ci[n] = 0;
  out[n++] = 0;
  ifkp_send_char(0, out, &n);
  ifkp_send_char(0, out, &n);
  ifkp_send_char(' ', out, &n);

  for (uint16_t i = 0; i < msg_len; i++) {
    uint8_t b1 = (uint8_t)msg[i];
    if (b1 == '\r') continue; // в ifkp_varicode.cxx: "Do NOT use CR, use LF instead"
    uint8_t clean_ascii = ' ';
    uint16_t ucp = b1;

    if ((b1 == 0xD0 || b1 == 0xD1) && (i + 1) < msg_len) {
      uint8_t b2 = (uint8_t)msg[++i];
      uint16_t combined = ((uint16_t)b1 << 8) | b2;
      ucp = ((uint16_t)(b1 & 0x1F) << 6) | (b2 & 0x3F);
      clean_ascii = (uint8_t)trans_utf8_to_ifkp_char(combined);
    } else if (b1 <= 0x7F) {
      clean_ascii = (uint8_t)trans_utf8_to_ifkp_char(b1);
    }

    s_msg_cp[cp_cnt] = ucp;
    s_cur_ci = cp_cnt++;
    ifkp_send_char(clean_ascii, out, &n);
  }

  // Завершающий пробел + send_char(0) для выталкивания последнего символа из буфера FLDIGI
  s_cur_ci = 0;
  ifkp_send_char(' ', out, &n);
  ifkp_send_char(0, out, &n);

  // Копируем сформированную последовательность абсолютных номеров тонов.
  for (uint16_t i = 0; i < n; i++) {
    s_tones[i] = out[i];
  }

  s_total = n;
  return s_total;
}

// ----------------------------------------------------------------------------
// Сервис: выдать тон по абсолютному расписанию
// ----------------------------------------------------------------------------
// ----------------------------------------------------------------------------
// Сервис: выдать тон по абсолютному расписанию
// ----------------------------------------------------------------------------
static bool ifkp_service(void) {
  if (s_finished) return true;

  uint64_t now = time_us_64();
  uint64_t t_slot = s_t0 + (uint64_t)s_pos * s_desc.symbol_us;

  if (now < t_slot) return true;

  // s_pos указывает на следующий тон.

  // Последний тон уже выдержан полный интервал.
  if (s_pos >= s_total) {
    s_finished = true;
    vfo_key(false);
    led_tx(false);

    if (Serial) Serial.println(F("[IFKP] TX complete"));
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
  // Последний тон удерживается до следующего слота.
  return true;
}

static void ifkp_start(uint64_t t0_us) {
  s_t0 = t0_us;
  s_pos = 0;
  s_printed_ci = 0;
  s_finished = (s_total == 0);

  if (s_finished) {
    vfo_key(false);
    led_tx(false);
    return;
  }

  // Включаем VFO: vfo_tone() требует состояния s_keyed.
  vfo_key(true);

  // Сразу задаём первый информационный тон.
  if (!vfo_tone(s_tones[0])) {
    diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);
    s_finished = true;
    vfo_key(false);
    led_tx(false);
    return;
  }

  // Первый тон уже установлен. Следующий — в слоте №1.
  uint8_t ci0 = s_tone_ci[0];
  s_printed_ci = ci0;
  uint16_t cp0 = ci0 ? s_msg_cp[ci0] : 0;
  if (cp0) disp_put_cp(cp0);
  disp_tx_slot_us(s_desc.symbol_us);
  gui_status_set_char(cp0, 0, s_total);
  s_pos = 1;
  led_tx(true);
}

static void ifkp_abort(void) {
  s_finished = true;
  s_pos = s_total;

  vfo_key(false);
  led_tx(false);

  if (Serial) Serial.println(F("[IFKP] TX aborted"));
}

static bool ifkp_is_finished(void) { return s_finished; }

bool ifkp_load_message(const char* msg) {
  return ifkp_encode(msg, nullptr, 0) > 0;
}

static const Mode s_ifkp = {
  .desc        = ifkp_desc,
  .encode      = ifkp_encode,
  .start       = ifkp_start,
  .service     = ifkp_service,
  .abort       = ifkp_abort,
  .is_finished = ifkp_is_finished,
};

const Mode* mode_ifkp(void) { return &s_ifkp; }

