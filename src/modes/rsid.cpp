// ============================================================================
// src/modes/rsid.cpp — RSID-маркер: 16 тонов + парковочный тон на паузе
// Шаг 11025/1024 Гц, символ 1024/11025 с. Код мода → 3 ниббла (12 бит)
// + 12 паритетных (RS(15,3) over GF(16)).
//
// Сетка расширена до 33 тонов, чтобы на паузе между ESCAPE и вторым бёрстом
// уводить несущую на тон 0 (парковка, вне полосы декодера RSID), НЕ снимая
// ключ. Тоны RSID — индексы 17..32 (сдвиг +17). Тон 0 = freq_hz - 258.388 Гц.
// ============================================================================

#include <string.h>
#include "mode_iface.h"
#include "rsid.h"
#include "../vfo/vfo_iface.h"
#include "../vfo/vfo.h"
#include "../diagnostics.h"
#include "../beacon_state.h"
#include "../ui/gui_status.h"
#include "../storage/config_parser.h"

extern void vfo_si5351_set_deadline(uint64_t t_boundary_us);

#define RSID_NTONES       16
#define RSID_STEP_MILLIHZ 10767ULL
#define RSID_SYMBOL_US    92880UL
#define RSID_NSYMS        15
#define RSID_TONE_MUTE    0xFF      // маркер паузы (тишина)
//#define RSID_BASE_OFFSET_MHZ (-75366LL)
#define RSID_BASE_OFFSET_MHZ (-75366LL)
///#define RSID_BASE_OFFSET_MHZ (-80750LL)

// ----------------------------------------------------------------------------
#define RSID_ESCAPE_CODE  6          // ESCAPE-бёрст для второго набора (RSID2)
#define RSID_GAP_SYMS     10         // Пауза между ESCAPE и вторым бёрстом (fldigi: 10 символов)
#define RSID_MAX_SYMS     (2 * RSID_NSYMS + RSID_GAP_SYMS) // 40 слотов

static uint8_t  s_tones[RSID_MAX_SYMS];
static uint16_t s_total;
static uint16_t s_pos;
static uint64_t s_t0;
static bool     s_finished;
static uint16_t s_applied      = 0xFFFF;
static bool     s_muted        = false;
static uint32_t s_rsid_freq_hz = 0;

void rsid_set_freq(uint32_t freq_hz) { s_rsid_freq_hz = freq_hz; }

// ----------------------------------------------------------------------------
// Кодирование по fldigi rsid.cxx Encode(): RS(15,3) над GF(16).
// ----------------------------------------------------------------------------
static const uint8_t RSID_SQUARES[256] = {
  0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
  0, 1, 2, 3, 4, 5, 6, 7, 8, 9,10,11,12,13,14,15,
  0, 2, 4, 6, 8,10,12,14, 9,11,13,15, 1, 3, 5, 7,
  0, 3, 6, 5,12,15,10, 9, 1, 2, 7, 4,13,14,11, 8,
  0, 4, 8,12, 9,13, 1, 5,11,15, 3, 7, 2, 6,10,14,
  0, 5,10,15,13, 8, 7, 2, 3, 6, 9,12,14,11, 4, 1,
  0, 6,12,10, 1, 7,13,11, 2, 4,14, 8, 3, 5,15, 9,
  0, 7,14, 9, 5, 2,11,12,10,13, 4, 3,15, 8, 1, 6,
  0, 8, 9, 1,11, 3, 2,10,15, 7, 6,14, 4,12,13, 5,
  0, 9,11, 2,15, 6, 4,13, 7,14,12, 5, 8, 1, 3,10,
  0,10,13, 7, 3, 9,14, 4, 6,12,11, 1, 5,15, 8, 2,
  0,11,15, 4, 7,12, 8, 3,14, 5, 1,10, 9, 2, 6,13,
  0,12, 1,13, 2,14, 3,15, 4, 8, 5, 9, 6,10, 7,11,
  0,13, 3,14, 6,11, 5, 8,12, 1,15, 2,10, 7, 9, 4,
  0,14, 5,11,10, 4,15, 1,13, 3, 8, 6, 7, 9, 2,12,
  0,15, 7, 8,14, 1, 9, 6, 5,10, 2,13,11, 4,12, 3
};

static const uint8_t RSID_INDICES[12] = {2, 4, 8, 9, 11, 15, 7, 14, 5, 10, 13, 3};

static uint16_t rsid_encode(uint16_t code, uint8_t* tones, uint16_t buf_size) {
  if (buf_size < RSID_NSYMS) return 0;

  uint8_t rsid[RSID_NSYMS] = {0};
  rsid[0] = (uint8_t)((code >> 8) & 0x0F);
  rsid[1] = (uint8_t)((code >> 4) & 0x0F);
  rsid[2] = (uint8_t)(code & 0x0F);

  for (int i = 0; i < 12; i++) {
    for (int j = RSID_NSYMS - 1; j > 0; j--)
      rsid[j] = rsid[j - 1] ^ RSID_SQUARES[(rsid[j] << 4) + RSID_INDICES[i]];
    rsid[0] = RSID_SQUARES[(rsid[0] << 4) + RSID_INDICES[i]];
  }

  memcpy(tones, rsid, RSID_NSYMS);
  return RSID_NSYMS;
}

// Функция проверки второго списка
static inline bool rsid_is_list2(uint16_t code) {
  return code >= 450;
}

// ----------------------------------------------------------------------------
static const ModeDesc s_desc = {
  .id              = MODE_RSID,
  .ntones          = RSID_NTONES,
  .step_mHz        = RSID_STEP_MILLIHZ,
  .symbol_us       = RSID_SYMBOL_US,
  .narrowband      = false,     // узкая частота не даёт точности тона
  .max_msg_len     = 0,
  .base_offset_mHz = RSID_BASE_OFFSET_MHZ,
};

static const ModeDesc* rsid_desc(void) { return &s_desc; }

static void rsid_start(uint64_t t0_us) {
  s_t0       = t0_us;
  s_pos      = 0;
  s_applied  = 0xFFFF;
  s_finished = (s_total == 0);
}

static bool rsid_service(void) {
  if (s_finished) return true;

  const uint64_t now = time_us_64();
  if (now < s_t0) return true;

  const uint64_t elapsed = now - s_t0;
  const uint16_t slot = elapsed / RSID_SYMBOL_US;

  // Удерживаем последний символ (slot == s_total - 1) полные 92.88 мс до завершения!
  if (slot >= s_total) {
    vfo_key(false);
    s_finished = true;
    return true;
  }

  if (s_applied == slot) return true;

  const uint64_t t_slot = s_t0 + (uint64_t)slot * RSID_SYMBOL_US;

  if (vfo_active_backend() == VFO_BACKEND_SI5351)
    vfo_si5351_set_deadline(t_slot + RSID_SYMBOL_US);

  if (s_tones[slot] == RSID_TONE_MUTE) {
    if (!s_muted) {
      vfo_key(false);
      s_muted = true;
    }
    // Активное ожидание ровно 10 символов паузы — как mfsk_wait_symbol()
    // в thor_modem.cpp. Не отдаём управление loop(), чтобы тайминг не «плыл».
    const uint64_t pause_end = s_t0 +
        (uint64_t)(slot + RSID_GAP_SYMS) * RSID_SYMBOL_US;
    while (time_us_64() < pause_end) {
      watchdog_update();
      delayMicroseconds(20);
    }
    // Пауза закончилась; следующий вызов rsid_service() начнёт второй бёрст.
    s_applied = slot + RSID_GAP_SYMS - 1;
    s_pos = slot + RSID_GAP_SYMS;
    return true;
  }

  if (s_muted) {
    if (!vfo_key(true)) {
      diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);
      return false;
    }
    busy_wait_us(10);   // дать Core 1 применить тон до выдачи символа
    s_muted = false;
  }

  if (!vfo_tone(s_tones[slot])) {
    diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);
    return false;
  }

  gui_status_set_char(0, slot, s_total);
  s_applied = slot;
  s_pos = slot + 1;

  return true;
}

static void rsid_abort(void) { s_finished = true; }
static bool rsid_is_finished(void) { return s_finished; }

bool rsid_load_code(uint16_t code, bool reverse) {
  if (code > 0x0FFF) {
    Serial.printf("[RSID] code=%u вне диапазона (max 4095)\n", (unsigned)code);
    return false;
  }
  s_total = 0;

  // Условие выбора второго списка
  if (rsid_is_list2(code)) {
    // Второй набор RSID (fldigi RSID_LIST2): ESCAPE + пауза 10 символов + код
    uint16_t n1 = rsid_encode(RSID_ESCAPE_CODE, s_tones, sizeof(s_tones));
    if (n1 == 0) return false;

    for (uint16_t g = 0; g < RSID_GAP_SYMS; g++)
      s_tones[n1 + g] = RSID_TONE_MUTE;

    uint16_t n2 = rsid_encode(code, s_tones + n1 + RSID_GAP_SYMS,
                              sizeof(s_tones) - n1 - RSID_GAP_SYMS);
    if (n2 == 0) return false;

    s_total = n1 + RSID_GAP_SYMS + n2;
    Serial.printf("[RSID] ESCAPE=%u + gap + code=%u rev=%d tones=%u:",
                  (unsigned)RSID_ESCAPE_CODE, (unsigned)code, (int)reverse, (unsigned)s_total);
  } else {
    s_total = rsid_encode(code, s_tones, sizeof(s_tones));
    Serial.printf("[RSID] code=%u rev=%d tones=%u:",
                  (unsigned)code, (int)reverse, (unsigned)s_total);
  }

  if (reverse) {
    for (uint16_t i = 0; i < s_total; i++)
      s_tones[i] = (RSID_NTONES - 1) - s_tones[i];
  }

  for (uint16_t i = 0; i < s_total; i++)
    Serial.printf(" %u", (unsigned)s_tones[i]);
  Serial.println();
  return s_total > 0;
}

static const Mode s_rsid = {
  .desc = rsid_desc, .encode = nullptr, .start = rsid_start,
  .service = rsid_service, .abort = rsid_abort, .is_finished = rsid_is_finished,
};

const Mode* mode_rsid(void) { return &s_rsid; }

