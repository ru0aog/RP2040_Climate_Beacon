// ============================================================================
// src/modes/ax25.cpp — мода AX.25 300 бод (AFSK Bell 202 / NRZI / HDLC)
// Порт ax25_modem.cpp из RP2040_beacon: блокирующий цикл -> неблокирующий
// service() по абсолютному расписанию t0 + floor(k * 10000/3) мкс.
// ============================================================================

#include "mode_iface.h"
#include "ax25.h"
#include "../vfo/vfo_iface.h"
#include "../vfo/vfo.h"
#include "../diagnostics.h"
#include "../beacon_state.h"
#include "../disp/disp.h"
#include "../led.h"
#include "../ui/gui_status.h"
#include "../storage/config_parser.h"   // hw_cfg, tx_cfg
#include "pico/time.h"

// ----------------------------------------------------------------------------
// Параметры AX.25
// ----------------------------------------------------------------------------
#define AX25_MAX_PAYLOAD    100
#define AX25_MAX_BITS       1360

enum Ax25LineCode : uint8_t {
  AX25_LC_NRZI       = 0,  // классический AFSK + NRZI
  AX25_LC_G3RUH      = 1,  // спутниковый скремблер G3RUH (1 + X^12 + X^17) + NRZI
  AX25_LC_MANCHESTER = 2,  // манчестерское кодирование (2 чипа на бит)
};

static uint32_t     s_ax25_baud      = 300;   // скорость чипов/с (для Manchester = 2 * битрейт)
static uint16_t     s_ax25_shift_hz  = 200;
static Ax25LineCode s_ax25_line_code = AX25_LC_NRZI;

static ModeDesc s_desc = {
  .id              = MODE_AX25,
  .ntones          = 2,                  // mark + space
  .step_mHz        = 200000ULL,          // 200 Гц в мГц
  .symbol_us       = 3333,               // 300 бод: 3333.33 мкс
  .narrowband      = false,
  .max_msg_len     = AX25_MAX_PAYLOAD,
  .base_offset_mHz = 0,
};

void ax25_set_submode(uint32_t submode) {
  s_ax25_line_code = AX25_LC_NRZI;
  switch (submode) {
    // Классический AFSK + NRZI
    case 600u:
      s_ax25_baud = 600;   s_ax25_shift_hz = 400;   break;
    case 1200u:
      s_ax25_baud = 1200;  s_ax25_shift_hz = 1000;  break;
    case 2400u:
      s_ax25_baud = 2400;  s_ax25_shift_hz = 1600;  break;

    // Спутниковый FSK G3RUH (4800 / 9600 / 19200 бод, стандарт G3RUH/AMSAT h = 0.625)
    case 94800u:
      s_ax25_line_code = AX25_LC_G3RUH;
      s_ax25_baud = 4800;  s_ax25_shift_hz = 3000;  break; // ±1.5 кГц
    case 99600u:
      s_ax25_line_code = AX25_LC_G3RUH;
      s_ax25_baud = 9600;  s_ax25_shift_hz = 6000;  break; // ±3.0 кГц (стандарт G3RUH)
    case 919200u:
      s_ax25_line_code = AX25_LC_G3RUH;
      s_ax25_baud = 19200; s_ax25_shift_hz = 12000; break; // ±6.0 кГц

    // Manchester FSK (чиповая скорость = 2 * битрейт)
    case 81200u:
      s_ax25_line_code = AX25_LC_MANCHESTER;
      s_ax25_baud = 2400;  s_ax25_shift_hz = 2400;  break;
    case 82400u:
      s_ax25_line_code = AX25_LC_MANCHESTER;
      s_ax25_baud = 4800;  s_ax25_shift_hz = 4800;  break;
    case 83600u:
      s_ax25_line_code = AX25_LC_MANCHESTER;
      s_ax25_baud = 7200;  s_ax25_shift_hz = 6000;  break;
    case 84800u:
      s_ax25_line_code = AX25_LC_MANCHESTER;
      s_ax25_baud = 9600;  s_ax25_shift_hz = 8000;  break;
    case 87200u:
      s_ax25_line_code = AX25_LC_MANCHESTER;
      s_ax25_baud = 14400; s_ax25_shift_hz = 10000; break;

    default: // 300 бод КВ
      s_ax25_baud = 300;   s_ax25_shift_hz = 200;   break;
  }
  s_desc.step_mHz  = (uint64_t)s_ax25_shift_hz * 1000ULL;
  s_desc.symbol_us = (uint32_t)(1000000UL / s_ax25_baud);
}

static const ModeDesc* ax25_desc(void) { return &s_desc; }

#define s_bits   ((uint8_t*)(g_mode_scratch + 0))
#define s_bit_ci ((uint16_t*)(g_mode_scratch + AX25_MAX_BITS))
static uint16_t          s_total;
static volatile uint16_t s_pos;
static uint64_t          s_t0;
static volatile bool     s_finished = true;
static volatile bool     s_tone_state;
static volatile bool     s_vfo_err = false;
static bool              s_inverted;
static repeating_timer_t s_hw_timer;
static bool              s_hw_timer_active = false;
static uint16_t s_msg_cp[AX25_MAX_PAYLOAD + 1];
static uint16_t s_cur_ci;
static uint16_t s_printed_ci;

// ----------------------------------------------------------------------------
// CRC-16/X.25 (reflected 0x8408, init 0xFFFF, final XOR 0xFFFF)
// ----------------------------------------------------------------------------
static uint16_t ax25_fcs_update(uint16_t fcs, uint8_t b) {
  fcs ^= b;
  for (int i = 0; i < 8; ++i) {
    if (fcs & 1u) fcs = (uint16_t)((fcs >> 1) ^ 0x8408u);
    else          fcs = (uint16_t)(fcs >> 1);
  }
  return fcs;
}

// ----------------------------------------------------------------------------
// HDLC: bit stuffing, NRZI, упаковка в s_bits[]
// ----------------------------------------------------------------------------
static uint16_t s_n;         // текущий индекс в s_bits
static uint8_t  s_ones;      // счётчик последовательных единиц
static bool     s_nrzi_mark; // текущее состояние NRZI (true = mark)
static uint32_t s_g3ruh_sr;  // 17-битный сдвиговый регистр скремблера G3RUH (1 + X^12 + X^17)

static inline void ax25_emit_chip(uint8_t chip_mark) {
  if (s_n >= AX25_MAX_BITS) return;
  s_bit_ci[s_n] = s_cur_ci;
  s_bits[s_n++] = chip_mark;
}

static void ax25_push_bit(uint8_t bit) {
  uint8_t b = bit & 1u;

  if (s_ax25_line_code == AX25_LC_MANCHESTER) {
    // Differential Manchester (UZ7HO): 0 -> переход на границе бита, 1 -> без перехода,
    // и обязательный переход в середине каждого бита
    if (b == 0u) s_nrzi_mark = !s_nrzi_mark;
    uint8_t first = s_nrzi_mark ? 1u : 0u;
    ax25_emit_chip(first);
    ax25_emit_chip(first ^ 1u);
    return;
  }

  if (s_ax25_line_code == AX25_LC_G3RUH) {
    // Спутниковый стандарт G3RUH: СНАЧАЛА скремблер (1 + X^12 + X^17), ЗАТЕМ NRZI!
    uint8_t scr = (uint8_t)((b ^ (s_g3ruh_sr >> 11) ^ (s_g3ruh_sr >> 16)) & 1u);
    s_g3ruh_sr = ((s_g3ruh_sr << 1) | scr) & 0x1FFFFUL;
    if (scr == 0) s_nrzi_mark = !s_nrzi_mark;
    ax25_emit_chip(s_nrzi_mark ? 1u : 0u);
    return;
  }

  // Классический NRZI: 1 — тон не меняется, 0 — переключается
  if (b == 0) s_nrzi_mark = !s_nrzi_mark;
  ax25_emit_chip(s_nrzi_mark ? 1u : 0u);
}

static void ax25_put_byte_raw(uint8_t b) {
  for (int i = 0; i < 8; ++i) ax25_push_bit((b >> i) & 1u);
}

static void ax25_put_byte(uint8_t b, uint16_t* fcs) {
  if (fcs) *fcs = ax25_fcs_update(*fcs, b);
  for (int i = 0; i < 8; ++i) {
    uint8_t bit = (b >> i) & 1u;
    ax25_push_bit(bit);
    if (bit != 0) {
      if (++s_ones == 5) { ax25_push_bit(0); s_ones = 0; }
    } else {
      s_ones = 0;
    }
  }
}

static void ax25_put_addr(const char* call, uint8_t ssid, bool last, uint16_t* fcs) {
  if (!call) return;
  size_t len = strlen(call);
  if (len > 6) len = 6;
  for (int i = 0; i < 6; ++i) {
    char c = (i < (int)len) ? call[i] : ' ';
    c = (char)toupper((unsigned char)c);
    ax25_put_byte((uint8_t)((uint8_t)c << 1), fcs);
  }
  ax25_put_byte((uint8_t)(0x60u | ((ssid & 0x0Fu) << 1) | (last ? 0x01u : 0x00u)), fcs);
}

// ----------------------------------------------------------------------------
// Кодирование: payload -> битовая последовательность (NRZI уже применён)
// ----------------------------------------------------------------------------
static uint16_t ax25_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {
  (void)tones; (void)buf_size;
  s_n = 0;
  s_ones = 0;
  s_nrzi_mark = true;
  s_g3ruh_sr = 0x1FFFFUL;
  s_msg_cp[0] = 0;
  s_cur_ci = 0;

  // Преамбула по стандарту AX.25 (TXDELAY ~300 мс: 45 флагов на 1200 бод, 12 на 300 бод)
int nflags = (s_ax25_line_code == AX25_LC_MANCHESTER) ? 20 :
             (s_ax25_baud >= 19200u) ? 100 :
             (s_ax25_baud >= 9600u)  ? 80 :
             (s_ax25_baud >= 1200u)  ? 45 : 12;
  for (int i = 0; i < nflags; ++i) ax25_put_byte_raw(0x7E);

  // Адреса: dest (APRS, SSID из hw_cfg), src (tx_cfg.callsign, SSID 0)
  uint16_t fcs = 0xFFFF;
  ax25_put_addr(hw_cfg.ax25_dest_call.length() ? hw_cfg.ax25_dest_call.c_str() : "APRS",
                hw_cfg.ax25_dest_ssid, false, &fcs);
  ax25_put_addr(tx_cfg.callsign.c_str(), 0, true, &fcs);

  // Control = 0x03 (UI), PID = 0xF0
  ax25_put_byte(0x03, &fcs);
  ax25_put_byte(0xF0, &fcs);

  // Info
  size_t len = strlen(msg);
  if (len > AX25_MAX_PAYLOAD) len = AX25_MAX_PAYLOAD;
  uint16_t cp_cnt = 1;
  for (size_t i = 0; i < len; ) {
    uint8_t b1 = (uint8_t)msg[i++];
    uint16_t ucp = b1;
    if ((b1 == 0xD0 || b1 == 0xD1) && i < len) {
      uint8_t b2 = (uint8_t)msg[i++];
      ucp = ((uint16_t)(b1 & 0x1F) << 6) | (b2 & 0x3F);
      s_msg_cp[cp_cnt] = ucp;
      s_cur_ci = cp_cnt++;
      ax25_put_byte(b1, &fcs);
      ax25_put_byte(b2, &fcs);
    } else {
      s_msg_cp[cp_cnt] = ucp;
      s_cur_ci = cp_cnt++;
      ax25_put_byte(b1, &fcs);
    }
  }
  s_cur_ci = 0;

  // FCS (CRC-16/X.25), младший байт первым, final XOR 0xFFFF.
  // Сами байты FCS в CRC не входят — передаём nullptr.
  uint16_t fcs_out = fcs ^ 0xFFFFu;
  ax25_put_byte((uint8_t)(fcs_out & 0xFFu), nullptr);
  ax25_put_byte((uint8_t)((fcs_out >> 8) & 0xFFu), nullptr);

  // Завершающие флаги
  ax25_put_byte_raw(0x7E);
  ax25_put_byte_raw(0x7E);

  s_total = s_n;
  return s_n;
}

// ----------------------------------------------------------------------------
// Сервис: выдать бит по аппаратному таймеру (>= 2400 бод) или расписанию
// ----------------------------------------------------------------------------
static void ax25_stop_hw_timer(void) {
  if (s_hw_timer_active) {
    cancel_repeating_timer(&s_hw_timer);
    s_hw_timer_active = false;
  }
}

static inline bool ax25_emit_bit(uint16_t idx) {
  bool mark = s_bits[idx] != 0;
  if (mark != s_tone_state) {
    // Переключение тона: 0 = mark, 1 = space (или инверсно)
    uint8_t tone = mark ? (s_inverted ? 1 : 0) : (s_inverted ? 0 : 1);
    if (!vfo_tone(tone)) {
      s_vfo_err = true;
      return false;
    }
    s_tone_state = mark;
  }
  return true;
}

static bool ax25_timer_cb(repeating_timer_t* rt) {
  uint16_t pos = s_pos;
  if (s_finished || pos >= s_total) {
    s_finished = true;
    return false;
  }
  if (!ax25_emit_bit(pos)) {
    s_finished = true;
    return false;
  }
  uint16_t next_pos = (uint16_t)(pos + 1u);
  s_pos = next_pos;
  // Корректируем следующий интервал таймера по точному времени (next_pos + 1) * 1e6 / baud
  uint64_t t_cur  = ((uint64_t)next_pos * 1000000ULL) / (uint64_t)s_ax25_baud;
  uint64_t t_next = ((uint64_t)(next_pos + 1u) * 1000000ULL) / (uint64_t)s_ax25_baud;
  rt->delay_us = -(int64_t)(t_next - t_cur);
  return true;
}

static bool ax25_service(void) {
  if (s_vfo_err) {
    ax25_stop_hw_timer();
    s_vfo_err = false;
    s_finished = true;
    diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);
    led_tx(false);
    return false;
  }

  uint16_t cur_pos = s_pos;
  if (!s_hw_timer_active) {
    if (s_finished) return true;
    uint64_t now = time_us_64();
    uint64_t t_slot = s_t0 + ((uint64_t)cur_pos * 1000000ULL) / (uint64_t)s_ax25_baud;
    if (now < t_slot) return true;  // слот ещё не наступил
    if (cur_pos >= s_total) {
      s_finished = true;
      vfo_key(false);
      led_tx(false);
      if (Serial) Serial.println('"');
      return true;
    }
    if (!ax25_emit_bit(cur_pos)) {
      s_vfo_err = false;
      s_finished = true;
      diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);
      led_tx(false);
      return false;
    }
    led_tx(s_tone_state);
    cur_pos++;
    s_pos = cur_pos;
  }

  // Для быстрых мод (s_hw_timer_active) НЕ трогаем OLED и gui_status:
  // disp_put_cp() и gui_status_set_char() вызывают I2C/Serial.printf,
  // которые блокируют loop() на миллисекунды. На 9600 бод (104 мкс)
  // это 34 символа пропущено — декодер не может восстановить кадр.
  // Статусная строка обновляется в st_tx_prepare() и st_tx_stop().
  if (!s_hw_timer_active) {
    if (cur_pos > 0 && cur_pos <= s_total) {
      uint16_t disp_idx = (uint16_t)(cur_pos - 1u);
      uint16_t ci = s_bit_ci[disp_idx];
      if (ci > s_printed_ci) {
        uint16_t cp = s_msg_cp[ci];
        s_printed_ci = ci;
        if (cp) {
          disp_put_cp(cp);
          disp_tx_slot_us(25000UL);
        }
        gui_status_set_char(cp, disp_idx, s_total);
      }
    }
  }

  // Завершение передачи, отработанной аппаратным таймером (после полного последнего бита)
  if (s_hw_timer_active && s_finished) {
    ax25_stop_hw_timer();
    vfo_key(false);
    led_tx(false);
    if (Serial) Serial.println('"');
  }
  return true;
}

static void ax25_start(uint64_t t0_us) {
  ax25_stop_hw_timer();
  s_t0 = t0_us;
  s_pos = 0;
  s_printed_ci = 0;
  s_vfo_err = false;
  s_finished = (s_total == 0);
  s_tone_state = true;  // стартуем с mark
  if (!s_finished) {
    vfo_tone(s_inverted ? 1 : 0);
    gui_status_set_char(0, 0, s_total);
  }
  vfo_key(true);
  led_tx(true);

  // Для скоростных и спутниковых режимов (>= 2400 бод) и прямых DDS-движков
  // запускаем аппаратный таймер прерываний RP2040 с точным периодом 1e6/baud мкс
  if (!s_finished && s_ax25_baud >= 2400u && vfo_active_backend() != VFO_BACKEND_SI5351) {
    ax25_emit_bit(0);
    s_pos = 1;
    if (s_total <= 1) {
      s_finished = true;
    } else {
      int64_t period_us = -(int64_t)(1000000ULL / (uint64_t)s_ax25_baud);
      s_hw_timer_active = add_repeating_timer_us(period_us, ax25_timer_cb, nullptr, &s_hw_timer);
    }
  }
}

static void ax25_abort(void) {
  s_finished = true;
  ax25_stop_hw_timer();
  vfo_key(false);
  led_tx(false);
  if (Serial) Serial.println(F("\" (abort)"));
}

static bool ax25_is_finished(void) { return s_finished; }

// ----------------------------------------------------------------------------
// Внешний стык: загрузка сообщения, сырого KISS-кадра и подготовка частот
// ----------------------------------------------------------------------------
bool ax25_load_message(const char* payload) {
  if (!payload || !*payload) return false;
  return ax25_encode(payload, nullptr, 0) > 0;
}

bool ax25_load_raw_frame(const uint8_t* frame, uint16_t len) {
  // Минимальный кадр AX.25: 14 байт адресов + 1 байт Control = 15 байт; максимум ~140 байт
  if (!frame || len < 15u || len > 145u) return false;

  s_n = 0;
  s_ones = 0;
  s_nrzi_mark = true;
  s_g3ruh_sr = 0x1FFFFUL;
  s_msg_cp[0] = 0;
  s_cur_ci = 0;

  int nflags = (s_ax25_line_code == AX25_LC_MANCHESTER) ? 20 :
               (s_ax25_baud >= 19200u) ? 100 :
               (s_ax25_baud >= 9600u)  ? 80 :
               (s_ax25_baud >= 1200u)  ? 45 : 12;
  for (int i = 0; i < nflags; ++i) ax25_put_byte_raw(0x7E);

  uint16_t fcs = 0xFFFFu;
  for (uint16_t i = 0; i < len; ++i) {
    ax25_put_byte(frame[i], &fcs);
  }

  uint16_t fcs_out = fcs ^ 0xFFFFu;
  ax25_put_byte((uint8_t)(fcs_out & 0xFFu), nullptr);
  ax25_put_byte((uint8_t)((fcs_out >> 8) & 0xFFu), nullptr);

  ax25_put_byte_raw(0x7E);
  ax25_put_byte_raw(0x7E);

  s_total = s_n;
  return s_n > 0;
}

void ax25_prepare_frequencies(uint32_t center_hz, bool invert) {
  s_inverted = invert;
  uint32_t half = (uint32_t)(s_ax25_shift_hz / 2u);
  uint64_t mark_mHz = (uint64_t)(center_hz - half) * 1000ULL;
  vfo_prepare_grid(mark_mHz, (uint64_t)s_ax25_shift_hz * 1000ULL, 2, false);
}

// ----------------------------------------------------------------------------
static const Mode s_ax25 = {
  .desc        = ax25_desc,
  .encode      = ax25_encode,
  .start       = ax25_start,
  .service     = ax25_service,
  .abort       = ax25_abort,
  .is_finished = ax25_is_finished,
};

const Mode* mode_ax25(void) { return &s_ax25; }

