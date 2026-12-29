// ============================================================================
// src/ui/enc_ui.cpp — реализация декодера энкодера, жестов и экранных меню OLED
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "enc_ui.h"
#include "gui_cmd.h"
#include "gui_status.h"
#include "../rtc.h"
#include "../config.h"
#include "../scheduler.h"
#include "../beacon_state.h"
#include "../diagnostics.h"
#include "../disp/oled.h"
#include "../vfo/vfo_iface.h"
#include "../vfo/vfo.h"
#include "../trx/tx_seq.h"
#include "../sensors/sensors.h"
#include "../gps/gps.h"
#include "../modes/mode_iface.h"
#include "../storage/config_parser.h"
#include "../storage/file_manager.h"
#include "../storage/flash_store.h"

extern BeaconRuntime rt;
extern HwConfig      hw_cfg;
extern TxConfig      tx_cfg;
extern void          beacon_manual_run_task(uint8_t idx); // хелпер в RP2040_CW_Beacon.cpp
extern void          oled_get_tx_marquee(char* out_utf8, size_t out_len);

// ----------------------------------------------------------------------------
// Квадратурный декодер энкодера (ISR по CHANGE на A и B)
// ----------------------------------------------------------------------------
static int8_t            s_pin_a   = -1;
static int8_t            s_pin_b   = -1;
static int8_t            s_pin_btn = -1;
static volatile uint8_t  s_ab_prev      = 0;
static volatile int16_t  s_ab_acc       = 0;
static volatile int32_t  s_enc_steps    = 0;
static volatile uint64_t s_enc_last_us  = 0;
static volatile uint64_t s_enc_step_us  = 0;

static const int8_t kQuadTab[16] = {
   0, -1, +1,  0,
  +1,  0,  0, -1,
  -1,  0,  0, +1,
   0, +1, -1,  0
};

static void enc_isr(void) {
  if (s_pin_a < 0 || s_pin_b < 0) return;
  uint8_t cur = ((uint8_t)(digitalRead(s_pin_a) == LOW) << 1) |
                 (uint8_t)(digitalRead(s_pin_b) == LOW);
  uint8_t idx = (s_ab_prev << 2) | cur;
  s_ab_prev = cur;

  int8_t d = kQuadTab[idx];
  if (d == 0) return;

  int16_t div = (int16_t)hw_cfg.enc_div;
  if (div < 1) div = 1;
  if (div > 256) div = 256;

  s_ab_acc += d;

  if (div <= 4) {
    // Механический энкодер (1, 2 или 4 фронта на щелчок) с антидребезгом 2 мс
    int16_t half = (div >= 2) ? (div / 2) : 1;
    if (s_ab_acc >= div || s_ab_acc <= -div || (cur == 0 && (s_ab_acc >= half || s_ab_acc <= -half))) {
      uint64_t now_us = time_us_64();
      if (now_us - s_enc_step_us >= 2000ULL) {
        s_enc_steps += (s_ab_acc > 0) ? 1 : -1;
        s_enc_step_us = now_us;
      }
      s_ab_acc = 0;
    }
    if (cur == 0) s_ab_acc = 0;
  } else {
    // Оптический валкодер (div = 5..256 фронтов на шаг, без потери импульсов)
    while (s_ab_acc >= div) {
      s_enc_steps++;
      s_ab_acc -= div;
    }
    while (s_ab_acc <= -div) {
      s_enc_steps--;
      s_ab_acc += div;
    }
  }
}

// ----------------------------------------------------------------------------
// Экраны UI и состояние курсора
// ----------------------------------------------------------------------------
enum UiScreen : uint8_t {
  UI_NORMAL = 0,        // главный экран (CW VFO 16x24 или статус маяка)
  UI_CW_WPM_BIG,        // быстрая установка скорости WPM крупными цифрами 16x24
  UI_CW_LIST,           // меню CW-передатчика
  UI_CW_EDIT,           // правка параметра CW
  UI_BCN_ROOT,          // главное меню Маяка
  UI_BCN_TASKS,         // выбор задачи TASK_00..31 или "+ Новая задача"
  UI_BCN_TASK_FIELDS,   // поля выбранной задачи
  UI_BCN_TASK_EDIT,     // правка поля задачи
  UI_BCN_TASK_FREQ,     // правка частоты задачи крупными цифрами 16x24
  UI_BCN_TASK_TEXT,     // посимвольный редактор текста задачи
  UI_BCN_RTC_EDIT,      // установка часов/даты RTC
  UI_BCN_RUN_LIST,      // выбор задачи для ручного старта
  UI_BCN_INFO           // системная информация (Vbat, температура, позывной)
};

static UiScreen s_screen      = UI_NORMAL;
static bool     s_locked      = false;
static bool     s_cursor_mode = false;
static uint8_t  s_digit_idx   = 5; // индекс 5 = разряд 1 кГц (0=100МГц .. 7=10Гц)
static uint8_t  s_menu_idx    = 0;
static uint8_t  s_bcn_view    = 0; // 0=Статус, 1=Часы, 2=Телеметрия, 3+=Задачи TX.TXT

static uint8_t bcn_collect_tasks(uint8_t out_idx[MAX_SCHEDULE_TASKS]) {
  TaskItem* tasks = scheduler_tasks();
  uint8_t cnt = 0;
  for (uint8_t i = 0; i < MAX_SCHEDULE_TASKS; i++) {
    if (tasks[i].freq_hz > 0) out_idx[cnt++] = i;
  }
  return cnt;
}

// Редактируемая задача TX.TXT
static uint8_t  s_task_idx    = 0;
static uint8_t  s_field_idx   = 0;
static char     s_edit_msg[96];
static uint8_t  s_msg_pos     = 0;
static bool     s_msg_char_edit = false;

// Редактируемые поля RTC
static uint16_t s_rtc_y = 2026;
static uint8_t  s_rtc_mo = 1, s_rtc_d = 1, s_rtc_h = 0, s_rtc_mi = 0, s_rtc_se = 0, s_rtc_wd = 1;
static uint8_t  s_rtc_field = 0; // 0=Год 1=Мес 2=День 3=Час 4=Мин 5=Сек 6=ДеньНед 7=Сохранить

// Жесты кнопки
static bool     s_btn_raw         = false;
static bool     s_btn_lvl         = false;
static uint32_t s_btn_deb_ms      = 0;
static uint32_t s_btn_down_ms     = 0;
static uint32_t s_btn_lockout_ms  = 0;
static bool     s_hold_3s_done    = false;
static uint8_t  s_click_cnt       = 0;
static uint32_t s_click_wait_ms   = 0;

// Автосохранение в SET.TXT / TX.TXT через 10 с бездействия
static bool     s_dirty_set     = false;
static bool     s_dirty_tx      = false;
static uint32_t s_save_due_ms   = 0;

static void touch_set_save(void) { s_dirty_set = true; s_save_due_ms = millis() + 10000UL; }
static void touch_tx_save(void)  { s_dirty_tx  = true; s_save_due_ms = millis() + 10000UL; }

// ----------------------------------------------------------------------------
// Сериализация SET.TXT и TX.TXT во Flash
// ----------------------------------------------------------------------------
static void set_txt_update_u32(const char* tag, uint32_t val) {
  const uint8_t* src = fm_file_data(FM_SET);
  uint32_t len = fm_file_size(FM_SET);
  char* const buf = g_txt_work_buf;
  const uint32_t cap = 4076u;
  char pat[24];
  int plen = snprintf(pat, sizeof(pat), "[%s]", tag);
  uint32_t out = 0, i = 0;
  bool replaced = false;
  while (i < len && out + 64 < cap) {
    uint32_t ls = i;
    while (i < len && src[i] != '\n') i++;
    uint32_t le = i;
    if (i < len && src[i] == '\n') i++;
    if (!replaced && (int)(le - ls) >= plen && memcmp(src + ls, pat, (size_t)plen) == 0) {
      out += (uint32_t)snprintf(buf + out, cap - out, "[%s]=%lu\r\n", tag, (unsigned long)val);
      replaced = true;
    } else {
      uint32_t cn = le - ls;
      if (out + cn + 2 < cap) {
        memcpy(buf + out, src + ls, cn);
        out += cn;
        while (out > 0 && (buf[out - 1] == '\r' || buf[out - 1] == '\n')) out--;
        buf[out++] = '\r'; buf[out++] = '\n';
      }
    }
  }
  if (!replaced && out + 48 < cap) {
    out += (uint32_t)snprintf(buf + out, cap - out, "[%s]=%lu\r\n", tag, (unsigned long)val);
  }
  fm_file_write(FM_SET, (const uint8_t*)buf, out);
}

static const char* mode_to_tx_str(uint8_t m) {
  switch (m) {
    case MODE_CW: return "CW"; case MODE_RTTY: return "RTTY"; case MODE_JTTY: return "JTTY";
    case MODE_HELL: return "HELL"; case MODE_WHELL: return "WHELL"; case MODE_AX25: return "AX25";
    case MODE_OLIVIA: return "OLIVIA"; case MODE_CONTESTIA: return "CONTESTIA";
    case MODE_MFSK16: return "MFSK"; case MODE_THOR: return "THOR";
    case MODE_NAVTEX: return "NAVTEX"; case MODE_DOMINOEX: return "DOMINOEX";
    case MODE_FSQ: return "FSQ"; case MODE_IFKP: return "IFKP";
    case MODE_WSPR: return "WSPR"; case MODE_QRSS: return "QRSS";
    case MODE_FT8: return "FT8"; case MODE_PSK31: return "PSK31";
    case MODE_SSTV: return "SSTV"; default: return "OFF";
  }
}

static void save_tx_tasks_to_fm(void) {
  char* const buf = g_txt_work_buf;
  const uint32_t cap = 4076u;
  const uint8_t* old_tx = fm_file_data(FM_TX);
  uint32_t old_len = fm_file_size(FM_TX);
  uint32_t out = 0;
  out += (uint32_t)snprintf(buf + out, cap - out,
      "[CALL]=%s\r\n[QTH]=%s\r\n[MSG]=%s\r\n",
      tx_cfg.callsign.c_str(), tx_cfg.qth.c_str(), tx_cfg.msg_template.c_str());

  TaskItem* tasks = scheduler_tasks();
  for (uint8_t i = 0; i < MAX_SCHEDULE_TASKS && out + 160 < cap; i++) {
    TaskItem* t = &tasks[i];
    if (!t->active && t->freq_hz == 0) continue;
    char days_s[20];
    if (t->is_next && i > 0) {
      strcpy(days_s, "NEXT");
    } else if (t->days == 0) {
      strcpy(days_s, "DAILY");
    } else {
      uint8_t p = 0;
      for (uint8_t d = 1; d <= 7; d++) if (t->days & (1u << d)) days_s[p++] = (char)('0' + d);
      days_s[p] = 0;
    }
    char ivl_s[12];
    if (t->interval_sec > 0) snprintf(ivl_s, sizeof(ivl_s), "S%u", (unsigned)t->interval_sec);
    else snprintf(ivl_s, sizeof(ivl_s), "%u", (unsigned)t->interval_min);

    out += (uint32_t)snprintf(buf + out, cap - out,
        "[TASK_%02u]=%s,%s,%02u:%02u,%02u:%02u,%s,%lu",
        (unsigned)i, t->active ? mode_to_tx_str(t->mode) : "OFF", days_s,
        (unsigned)t->start_hour, (unsigned)t->start_min,
        (unsigned)t->end_hour, (unsigned)t->end_min,
        ivl_s, (unsigned long)t->freq_hz);

    if (t->mode == MODE_RTTY) {
      uint16_t b = t->rtty_baud_x100 ? t->rtty_baud_x100 : 4545;
      int16_t sh = t->rtty_shift_hz ? t->rtty_shift_hz : 170;
      out += (uint32_t)snprintf(buf + out, cap - out, ",%u,%u.%02u,%d",
          (unsigned)t->param, (unsigned)(b / 100), (unsigned)(b % 100), (int)sh);
    } else if (t->param > 0) {
      out += (uint32_t)snprintf(buf + out, cap - out, ",%u", (unsigned)t->param);
    }

    if (i == s_task_idx && s_edit_msg[0]) {
      out += (uint32_t)snprintf(buf + out, cap - out, " | %s", s_edit_msg);
    } else if (t->msg_len > 0 && (uint32_t)t->msg_offset + t->msg_len <= old_len) {
      uint16_t n = (t->msg_len < 95) ? t->msg_len : 95;
      out += (uint32_t)snprintf(buf + out, cap - out, " | %.*s", (int)n, (const char*)(old_tx + t->msg_offset));
    }
    out += (uint32_t)snprintf(buf + out, cap - out, "\r\n");
  }
  fm_file_write(FM_TX, (const uint8_t*)buf, out);
  cfg_parse_tx(fm_file_data(FM_TX), fm_file_size(FM_TX), &tx_cfg);
  memcpy(scheduler_tasks(), tx_cfg.tasks, sizeof(tx_cfg.tasks));
}

static void flush_autosave_to_flash(void) {
  if (!s_dirty_set && !s_dirty_tx) return;
  if (rt.is_transmitting || keyer_tx() || millis() < 5000UL) {
    s_save_due_ms = millis() + 2000UL;
    return;
  }
  if (s_dirty_set) {
    s_dirty_set = false;
    set_txt_update_u32("KEY_FREQ",    keyer_get_freq_hz());
    set_txt_update_u32("KEY_WPM",     keyer_wpm());
    set_txt_update_u32("KEY_TONE_HZ", keyer_tone_hz());
    set_txt_update_u32("KEY_MODE",    keyer_mode());
    set_txt_update_u32("KEY_WEIGHT",  hw_cfg.key_weight);
  }
  if (s_dirty_tx) {
    s_dirty_tx = false;
    save_tx_tasks_to_fm();
  }
  flash_store_request(FREQ_CONFIG);
  rt.config_pending = true;
  Serial.println(F("[ENC] автосохранение настроек во Flash"));
}

// ----------------------------------------------------------------------------
// Поразрядная математика частоты (8 знаков: 10 МГц .. 1 Гц)
// ----------------------------------------------------------------------------
// 8 значащих разрядов: от 256 МГц до 10 Гц (единицы Гц не отображаются)
static const uint32_t kPow10[8] = {
  100000000UL, 10000000UL, 1000000UL, 100000UL, 10000UL, 1000UL, 100UL, 10UL
};

static uint32_t calc_step_freq(uint32_t cur, int32_t steps, uint8_t d_idx) {
  uint32_t step = kPow10[d_idx];
  int64_t nf = (int64_t)cur + (int64_t)steps * (int64_t)step;
  if (nf < 8000LL)      nf = 8000LL;
  if (nf > 256000000LL) nf = 256000000LL;
  return (uint32_t)nf;
}

// ============================================================================
// src/ui/enc_ui.cpp — Часть 2 из 2: Меню CW + Меню Маяка (TX.TXT, RTC, рендер)
// ============================================================================

struct QrpBand { const char* name; uint32_t freq_hz; };
static const QrpBand kQrpBands[] = {
  { "160m (1.836)",  1836000UL }, { "80m  (3.555)",  3555000UL },
  { "40m  (7.030)",  7030000UL }, { "30m  (10.116)", 10116000UL },
  { "20m  (14.060)", 14060000UL }, { "17m  (18.086)", 18086000UL },
  { "15m  (21.060)", 21060000UL }, { "12m  (24.906)", 24906000UL },
  { "10m  (28.060)", 28060000UL },
};
static uint8_t s_band_idx = 4;

enum CwMenuItem   : uint8_t { M_CW_WPM = 0, M_CW_TONE, M_CW_MODE, M_CW_WEIGHT, M_CW_BAND, M_CW_COUNT };
enum BcnRootItem  : uint8_t { M_BCN_TASKS = 0, M_BCN_RTC, M_BCN_RUN, M_BCN_INFO, M_BCN_COUNT };
enum TaskFieldItem: uint8_t {
  TF_ACTIVE = 0, TF_MODE, TF_PARAM, TF_FREQ, TF_TRIG, TF_START, TF_END, TF_IVL, TF_TEXT, TF_COUNT
};

static const uint8_t kSchedModes[] = {
  MODE_CW, MODE_RTTY, MODE_WSPR, MODE_FT8, MODE_SSTV, MODE_PSK31, MODE_NAVTEX,
  MODE_QRSS, MODE_MFSK16, MODE_THOR, MODE_OLIVIA, MODE_CONTESTIA,
  MODE_DOMINOEX, MODE_HELL, MODE_WHELL, MODE_JTTY, MODE_AX25, MODE_FSQ, MODE_IFKP
};

static const uint16_t kMfskSubs[]   = { 4, 8, 11, 16, 22, 31, 32, 64, 128 };
static const uint16_t kThorSubs[]   = { 4, 5, 8, 11, 16, 22 };
static const uint16_t kDomxSubs[]   = { 4, 5, 8, 11, 16, 22 };
static const uint32_t kOlivSubs[]   = { 40125UL, 40250UL, 80250UL, 80500UL, 160500UL, 161000UL, 321000UL };
static const uint8_t  kFsqSubs[]    = { 15, 20, 30, 45, 60 };
static const uint8_t  kIfkpSubs[]   = { 5, 10, 20 };

static const char kTextAlphabet[] =
  " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789/.,-?{}=";

static const char* key_mode_label(uint8_t m) {
  switch (m) {
    case 1: return "Iambic A"; case 2: return "Iambic B"; case 3: return "Straight";
    case 4: return "Bug";      case 5: return "Ultimatic"; case 6: return "Plain";
    default: return "OFF";
  }
}

static int wrap_idx(int cur, int delta, int count) {
  if (count <= 0) return 0;
  int r = (cur + delta) % count;
  return (r < 0) ? (r + count) : r;
}

static void load_task_to_editor(uint8_t idx) {
  s_task_idx = idx;
  s_field_idx = 0;
  s_edit_msg[0] = 0;
  s_msg_pos = 0;
  s_msg_char_edit = false;
  TaskItem* t = &scheduler_tasks()[idx];
  if (t->freq_hz == 0) {
    // Инициализация нового слота
    memset(t, 0, sizeof(TaskItem));
    t->active = true;
    t->mode = MODE_CW;
    t->param = 20;
    t->end_hour = 23; t->end_min = 59;
    t->interval_sec = 60;
    t->freq_hz = 14065000UL;
    touch_tx_save();
  } else if (t->msg_len > 0 && (uint32_t)t->msg_offset + t->msg_len <= fm_file_size(FM_TX)) {
    uint16_t n = (t->msg_len < sizeof(s_edit_msg) - 1) ? t->msg_len : (sizeof(s_edit_msg) - 1);
    memcpy(s_edit_msg, fm_file_data(FM_TX) + t->msg_offset, n);
    s_edit_msg[n] = 0;
  }
}

static void cycle_task_submode(TaskItem* t, int32_t steps) {
  if (t->mode == MODE_CW) {
    int w = (t->param ? (int)t->param : 20) + (int)steps;
    t->param = (uint16_t)constrain(w, 5, 60);
  } else if (t->mode == MODE_RTTY) {
    static const uint16_t kBauds[] = { 4545, 5000, 7500 };
    int cur = 0;
    for (int i = 0; i < 3; i++) if (kBauds[i] == t->rtty_baud_x100) cur = i;
    t->rtty_baud_x100 = kBauds[wrap_idx(cur, (int)steps, 3)];
  } else if (t->mode == MODE_MFSK16) {
    int cur = 3;
    for (int i = 0; i < 9; i++) if (kMfskSubs[i] == t->param) cur = i;
    t->param = kMfskSubs[wrap_idx(cur, (int)steps, 9)];
  } else if (t->mode == MODE_THOR) {
    int cur = 3;
    for (int i = 0; i < 6; i++) if (kThorSubs[i] == t->param) cur = i;
    t->param = kThorSubs[wrap_idx(cur, (int)steps, 6)];
  } else if (t->mode == MODE_DOMINOEX) {
    int cur = 2;
    for (int i = 0; i < 6; i++) if (kDomxSubs[i] == t->param) cur = i;
    t->param = kDomxSubs[wrap_idx(cur, (int)steps, 6)];
  } else if (t->mode == MODE_OLIVIA || t->mode == MODE_CONTESTIA) {
    int cur = 2;
    for (int i = 0; i < 7; i++) if ((uint16_t)(kOlivSubs[i] / 100UL) == (uint16_t)(t->param / 100U)) cur = i;
    // Храним компактно в param: для Olivia/Contestia используем стандартные коды
    int nxt = wrap_idx(cur, (int)steps, 7);
    t->param = (uint16_t)(kOlivSubs[nxt] & 0xFFFFu);
  } else if (t->mode == MODE_FSQ) {
    int cur = 3;
    for (int i = 0; i < 5; i++) if (kFsqSubs[i] == t->param) cur = i;
    t->param = kFsqSubs[wrap_idx(cur, (int)steps, 5)];
  } else if (t->mode == MODE_IFKP) {
    int cur = 1;
    for (int i = 0; i < 3; i++) if (kIfkpSubs[i] == t->param) cur = i;
    t->param = kIfkpSubs[wrap_idx(cur, (int)steps, 3)];
  }
}

static void handle_rotate(int32_t steps) {
  if (steps == 0 || s_locked) return;

  if (s_screen == UI_NORMAL) {
    if (!keyer_cw_tx_mode()) {
      uint8_t tlist[MAX_SCHEDULE_TASKS];
      uint8_t total = (uint8_t)(3 + bcn_collect_tasks(tlist));
      s_bcn_view = (uint8_t)wrap_idx((int)s_bcn_view, (int)steps, (int)total);
      return;
    }
    if (s_cursor_mode) {
      s_digit_idx = (uint8_t)wrap_idx((int)s_digit_idx, (int)steps, 8);
    } else {
      keyer_set_freq_hz(calc_step_freq(keyer_get_freq_hz(), steps, s_digit_idx));
      touch_set_save();
    }
    return;
  }

  if (s_screen == UI_CW_WPM_BIG) {
    uint8_t w = (uint8_t)constrain((int)keyer_wpm() + (int)steps, 5, 60);
    keyer_set_wpm(w);
    hw_cfg.key_wpm = w;
    touch_set_save();
  } else if (s_screen == UI_CW_LIST) {
    s_menu_idx = (uint8_t)wrap_idx((int)s_menu_idx, (int)steps, M_CW_COUNT);
  } else if (s_screen == UI_CW_EDIT) {

    switch (s_menu_idx) {
      case M_CW_WPM: {
        uint8_t w = (uint8_t)constrain((int)keyer_wpm() + (int)steps, 5, 60);
        keyer_set_wpm(w); hw_cfg.key_wpm = w; touch_set_save();
        break;
      }
      case M_CW_TONE: {
        uint16_t t = (uint16_t)constrain((int)keyer_tone_hz() + (int)steps * 10, 200, 2000);
        hw_cfg.key_tone_hz = t; keyer_set_tone_hz(t); touch_set_save();
        break;
      }
      case M_CW_MODE: {
        uint8_t m = (uint8_t)(wrap_idx((int)keyer_mode() - 1, (int)steps, 6) + 1);
        hw_cfg.key_mode = m; keyer_set_mode(m); touch_set_save();
        break;
      }
      case M_CW_WEIGHT: {
        hw_cfg.key_weight = (uint8_t)constrain((int)hw_cfg.key_weight + (int)steps, 50, 150);
        touch_set_save();
        break;
      }
      case M_CW_BAND: {
        int cnt = (int)(sizeof(kQrpBands) / sizeof(kQrpBands[0]));
        s_band_idx = (uint8_t)wrap_idx((int)s_band_idx, (int)steps, cnt);
        keyer_set_freq_hz(kQrpBands[s_band_idx].freq_hz);
        touch_set_save();
        break;
      }
      default: break;
    }
  } else if (s_screen == UI_BCN_ROOT) {
    s_menu_idx = (uint8_t)wrap_idx((int)s_menu_idx, (int)steps, M_BCN_COUNT);
  } else if (s_screen == UI_BCN_TASKS || s_screen == UI_BCN_RUN_LIST) {
    s_menu_idx = (uint8_t)wrap_idx((int)s_menu_idx, (int)steps, MAX_SCHEDULE_TASKS);
  } else if (s_screen == UI_BCN_TASK_FIELDS) {
    s_field_idx = (uint8_t)wrap_idx((int)s_field_idx, (int)steps, TF_COUNT);
  } else if (s_screen == UI_BCN_TASK_FREQ) {
    TaskItem* t = &scheduler_tasks()[s_task_idx];
    if (s_cursor_mode) {
      s_digit_idx = (uint8_t)wrap_idx((int)s_digit_idx, (int)steps, 8);
    } else {
      t->freq_hz = calc_step_freq(t->freq_hz ? t->freq_hz : 14065000UL, steps, s_digit_idx);
      touch_tx_save();
    }
  } else if (s_screen == UI_BCN_TASK_EDIT) {
    TaskItem* t = &scheduler_tasks()[s_task_idx];
    switch (s_field_idx) {
      case TF_ACTIVE: t->active = !t->active; break;
      case TF_MODE: {
        int n = (int)(sizeof(kSchedModes) / sizeof(kSchedModes[0]));
        int cur = 0;
        for (int i = 0; i < n; i++) if (kSchedModes[i] == t->mode) cur = i;
        t->mode = kSchedModes[wrap_idx(cur, (int)steps, n)];
        t->param = 0;
        break;
      }
      case TF_PARAM: cycle_task_submode(t, steps); break;
      case TF_TRIG:
        if (s_task_idx > 0) t->is_next = !t->is_next;
        else t->days = (t->days == 0) ? 0x3E : 0; // DAILY <-> Пн-Пт
        break;
      case TF_START: {
        int m = wrap_idx((int)t->start_hour * 60 + t->start_min, (int)steps * 5, 1440);
        t->start_hour = (uint8_t)(m / 60); t->start_min = (uint8_t)(m % 60);
        break;
      }
      case TF_END: {
        int m = wrap_idx((int)t->end_hour * 60 + t->end_min, (int)steps * 5, 1440);
        t->end_hour = (uint8_t)(m / 60); t->end_min = (uint8_t)(m % 60);
        break;
      }
      case TF_IVL: {
        if (t->is_next || t->interval_sec > 0) {
          int s = constrain((int)t->interval_sec + (int)steps * 5, 5, 3600);
          t->interval_sec = (uint16_t)s; t->interval_min = 0;
        } else {
          int m = constrain((int)t->interval_min + (int)steps, 1, 1440);
          t->interval_min = (uint16_t)m;
        }
        break;
      }
      default: break;
    }
    touch_tx_save();
  } else if (s_screen == UI_BCN_TASK_TEXT) {
    size_t slen = strlen(s_edit_msg);
    if (!s_msg_char_edit) {
      int maxp = (slen < sizeof(s_edit_msg) - 2) ? (int)slen : (int)(sizeof(s_edit_msg) - 2);
      s_msg_pos = (uint8_t)wrap_idx((int)s_msg_pos, (int)steps, maxp + 1);
    } else {
      int alen = (int)(sizeof(kTextAlphabet) - 1);
      char cur = s_edit_msg[s_msg_pos];
      int ci = 0;
      for (int i = 0; i < alen; i++) if (kTextAlphabet[i] == cur) ci = i;
      char nc = kTextAlphabet[wrap_idx(ci, (int)steps, alen)];
      if (s_msg_pos >= slen) { s_edit_msg[s_msg_pos] = nc; s_edit_msg[s_msg_pos + 1] = 0; }
      else s_edit_msg[s_msg_pos] = nc;
      // Обрезаем хвостовые пробелы
      size_t L = strlen(s_edit_msg);
      while (L > 0 && s_edit_msg[L - 1] == ' ') s_edit_msg[--L] = 0;
      touch_tx_save();
    }
  } else if (s_screen == UI_BCN_RTC_EDIT) {
    switch (s_rtc_field) {
      case 0: s_rtc_y  = (uint16_t)constrain((int)s_rtc_y + (int)steps, 2024, 2099); break;
      case 1: s_rtc_mo = (uint8_t)(wrap_idx((int)s_rtc_mo - 1, (int)steps, 12) + 1); break;
      case 2: s_rtc_d  = (uint8_t)(wrap_idx((int)s_rtc_d  - 1, (int)steps, 31) + 1); break;
      case 3: s_rtc_h  = (uint8_t)wrap_idx((int)s_rtc_h,  (int)steps, 24); break;
      case 4: s_rtc_mi = (uint8_t)wrap_idx((int)s_rtc_mi, (int)steps, 60); break;
      case 5: s_rtc_se = (uint8_t)wrap_idx((int)s_rtc_se, (int)steps, 60); break;
      case 6: s_rtc_wd = (uint8_t)(wrap_idx((int)s_rtc_wd - 1, (int)steps, 7) + 1); break;
      default: break;
    }
  }
}

static void on_single_click(void) {
  if (s_screen == UI_CW_WPM_BIG) {
    s_screen = UI_NORMAL;
    return;
  }
  if (s_screen == UI_NORMAL) {
    if (keyer_cw_tx_mode()) {
      s_cursor_mode = !s_cursor_mode;
    } else if (rt.is_transmitting || rt.state == ST_TX_PREPARE || rt.state == ST_TX_ACTIVE) {
      beacon_request_tx_stop(TX_STOP_CMD);
    } else if (s_bcn_view >= 3) {
      uint8_t tlist[MAX_SCHEDULE_TASKS];
      uint8_t n = bcn_collect_tasks(tlist);
      uint8_t pos = (uint8_t)(s_bcn_view - 3);
      if (pos < n) {
        beacon_manual_run_task(tlist[pos]);
        s_bcn_view = 0; // автопереход на крупный экран бегущей строки эфира
      }
    }
  }
  else if (s_screen == UI_CW_LIST) {
    s_screen = UI_CW_EDIT;
  } else if (s_screen == UI_CW_EDIT) {
    s_screen = UI_CW_LIST;
  } else if (s_screen == UI_BCN_ROOT) {
    if (s_menu_idx == M_BCN_TASKS) { s_menu_idx = 0; s_screen = UI_BCN_TASKS; }
    else if (s_menu_idx == M_BCN_RTC) {
      rtc_get_datetime(&s_rtc_y, &s_rtc_mo, &s_rtc_d, &s_rtc_h, &s_rtc_mi, &s_rtc_se, &s_rtc_wd);
      s_rtc_field = 0;
      s_screen = UI_BCN_RTC_EDIT;
    } else if (s_menu_idx == M_BCN_RUN) { s_menu_idx = 0; s_screen = UI_BCN_RUN_LIST; }
    else if (s_menu_idx == M_BCN_INFO) { s_screen = UI_BCN_INFO; }
  } else if (s_screen == UI_BCN_TASKS) {
    load_task_to_editor(s_menu_idx);
    s_screen = UI_BCN_TASK_FIELDS;
  } else if (s_screen == UI_BCN_RUN_LIST) {
    beacon_manual_run_task(s_menu_idx);
    s_screen = UI_NORMAL;
  } else if (s_screen == UI_BCN_TASK_FIELDS) {
    if (s_field_idx == TF_FREQ) { s_cursor_mode = false; s_screen = UI_BCN_TASK_FREQ; }
    else if (s_field_idx == TF_TEXT) { s_msg_pos = 0; s_msg_char_edit = false; s_screen = UI_BCN_TASK_TEXT; }
    else s_screen = UI_BCN_TASK_EDIT;
  } else if (s_screen == UI_BCN_TASK_EDIT) {
    s_screen = UI_BCN_TASK_FIELDS;
  } else if (s_screen == UI_BCN_TASK_FREQ) {
    s_cursor_mode = !s_cursor_mode;
  } else if (s_screen == UI_BCN_TASK_TEXT) {
    s_msg_char_edit = !s_msg_char_edit;
  } else if (s_screen == UI_BCN_RTC_EDIT) {
    if (s_rtc_field < 7) s_rtc_field++;
    else {
      rtc_set_datetime(s_rtc_y, s_rtc_mo, s_rtc_d, s_rtc_h, s_rtc_mi, s_rtc_se, s_rtc_wd);
      rtc_clear_osf();
      s_screen = UI_BCN_ROOT;
    }
  }
}

static void on_double_click(void) {
  if (s_screen == UI_CW_WPM_BIG) {
    s_screen = UI_NORMAL;
    return;
  }
  if (s_screen == UI_NORMAL && keyer_cw_tx_mode()) {
    if (s_cursor_mode) {
      if (s_digit_idx < 7) {
        uint32_t step = kPow10[s_digit_idx];
        uint32_t nf = (keyer_get_freq_hz() / step) * step;
        keyer_set_freq_hz(nf < 8000UL ? 8000UL : nf);
        touch_set_save();
      }
    } else {
      s_screen = UI_CW_WPM_BIG;
    }
  } else if (s_screen == UI_BCN_TASK_FREQ && s_cursor_mode && s_digit_idx < 7) {
    TaskItem* t = &scheduler_tasks()[s_task_idx];
    uint32_t step = kPow10[s_digit_idx];
    uint32_t nf = (t->freq_hz / step) * step;
    t->freq_hz = (nf < 8000UL ? 8000UL : nf);
    touch_tx_save();
  }
}

static void on_medium_hold(void) {
  s_cursor_mode = false;
  if (s_screen == UI_CW_WPM_BIG) {
    s_screen = UI_NORMAL;
    return;
  }
  if (s_screen == UI_NORMAL) {
    s_menu_idx = 0;
    s_screen = keyer_cw_tx_mode() ? UI_CW_LIST : UI_BCN_ROOT;
  } else if (s_screen == UI_BCN_TASK_FREQ || s_screen == UI_BCN_TASK_TEXT || s_screen == UI_BCN_TASK_EDIT) {
    s_screen = UI_BCN_TASK_FIELDS;
  } else if (s_screen == UI_BCN_TASK_FIELDS) {
    s_screen = UI_BCN_TASKS;
  } else if (s_screen == UI_BCN_TASKS || s_screen == UI_BCN_RTC_EDIT ||
             s_screen == UI_BCN_RUN_LIST || s_screen == UI_BCN_INFO) {
    s_screen = UI_BCN_ROOT;
  } else {
    s_screen = UI_NORMAL;
  }
}

// ----------------------------------------------------------------------------
// Инициализация, опрос и рендер OLED
// ----------------------------------------------------------------------------
void enc_ui_init(void) {
  if (s_pin_a >= 0) { detachInterrupt(digitalPinToInterrupt(s_pin_a)); s_pin_a = -1; }
  if (s_pin_b >= 0) { detachInterrupt(digitalPinToInterrupt(s_pin_b)); s_pin_b = -1; }
  s_pin_btn = -1; s_enc_steps = 0; s_ab_acc = 0;

  if (hw_cfg.pin_enc_a >= 0 && hw_cfg.pin_enc_b >= 0 && hw_cfg.pin_enc_a != hw_cfg.pin_enc_b) {
    s_pin_a = hw_cfg.pin_enc_a; s_pin_b = hw_cfg.pin_enc_b;
    pinMode(s_pin_a, INPUT_PULLUP); pinMode(s_pin_b, INPUT_PULLUP);
    s_ab_prev = ((uint8_t)(digitalRead(s_pin_a) == LOW) << 1) | (uint8_t)(digitalRead(s_pin_b) == LOW);
    attachInterrupt(digitalPinToInterrupt(s_pin_a), enc_isr, CHANGE);
    attachInterrupt(digitalPinToInterrupt(s_pin_b), enc_isr, CHANGE);
  }
  if (hw_cfg.pin_enc_btn >= 0) {
    s_pin_btn = hw_cfg.pin_enc_btn;
    pinMode(s_pin_btn, INPUT_PULLUP);
  }
}

void enc_ui_poll(void) {
  uint32_t now = millis();
  if (!keyer_cw_tx_mode() && (s_screen == UI_CW_LIST || s_screen == UI_CW_EDIT)) s_screen = UI_NORMAL;
  if (keyer_cw_tx_mode() && s_screen >= UI_BCN_ROOT) s_screen = UI_NORMAL;

  int32_t steps = 0;
  noInterrupts(); steps = s_enc_steps; s_enc_steps = 0; interrupts();
  // Игнорируем случайное микро-проворачивание вала при нажатии/отпускании кнопки
  if (steps != 0 && !s_btn_lvl && (int32_t)(now - s_btn_lockout_ms) >= 0) {
    oled_notify_activity();
    handle_rotate(steps);
  }

  if (s_pin_btn >= 0) {
    bool raw = (digitalRead(s_pin_btn) == LOW);
    if (raw != s_btn_raw) {
      s_btn_raw = raw;
      s_btn_deb_ms = now;
    } else if (raw != s_btn_lvl) {
      // 20 мс на нажатие, 35 мс на гашение дребезга при отпускании
      uint32_t deb_th = raw ? 20UL : 35UL;
      if ((uint32_t)(now - s_btn_deb_ms) >= deb_th) {
        s_btn_lvl = raw;
        s_btn_lockout_ms = now + 80UL; // 80 мс защита от случайного сдвига вала при клике
        oled_notify_activity();
        if (s_btn_lvl) {
          s_btn_down_ms = now;
          s_hold_3s_done = false;
        } else if (!s_hold_3s_done && !s_locked) {
          uint32_t held = now - s_btn_down_ms;
          if (held >= 550UL && held < 3000UL) {
            s_click_cnt = 0;
            on_medium_hold();
          } else if (held >= 15UL) {
            s_click_cnt++;
            if (s_click_cnt >= 2) {
              // Второй клик срабатывает мгновенно, не дожидаясь окончания окна!
              s_click_cnt = 0;
              on_double_click();
            } else {
              s_click_wait_ms = now + 220UL;
            }
          }
        }
      }
    }
    if (s_btn_lvl && !s_hold_3s_done && (now - s_btn_down_ms) >= 3000UL) {
      s_hold_3s_done = true; s_click_cnt = 0; s_locked = !s_locked;
    } else if (!s_btn_lvl && s_click_cnt == 1 && (int32_t)(now - s_click_wait_ms) >= 0) {
      s_click_cnt = 0;
      if (!s_locked) on_single_click();
    }
  }

  if ((s_dirty_set || s_dirty_tx) && (int32_t)(now - s_save_due_ms) >= 0) flush_autosave_to_flash();
}

bool enc_ui_owns_oled(void) {
  return true; // главный экран Маяка теперь тоже крупный (16x24) как и ТЛГ
}

bool enc_ui_is_big_freq(void) {
  if (s_locked) return true;
  if (s_screen == UI_NORMAL) return (keyer_cw_tx_mode() || s_bcn_view == 0);
  return (s_screen == UI_CW_WPM_BIG) || (s_screen == UI_BCN_TASK_FREQ);
}

void enc_ui_render_big_freq(char* line0, size_t len0, char* big_txt, size_t big_len,
                            int8_t* underline_col, uint8_t* progress_px) {
  *underline_col = -1;
  *progress_px   = 0;
  uint32_t f = 0;

  if (s_locked) {
    if (keyer_cw_tx_mode()) {
      f = keyer_get_freq_hz();
    } else {
      f = tx_seq_freq_hz();
      if (f == 0) f = scheduler_next_task_freq_hz();
      if (f == 0) f = hw_cfg.panel_freq_hz;
    }
    if (f > 256000000UL) f = 256000000UL;
    snprintf(big_txt, big_len, "%8lu", (unsigned long)(f / 10UL));
    if (s_btn_lvl && !s_hold_3s_done) {
      uint32_t held = millis() - s_btn_down_ms;
      uint32_t rem_ms = (held < 3000UL) ? (3000UL - held) : 0;
      uint32_t rem_d10 = (rem_ms + 99UL) / 100UL;
      snprintf(line0, len0, " РАЗБЛОК ЧЕРЕЗ %u.%uс",
               (unsigned)(rem_d10 / 10U), (unsigned)(rem_d10 % 10U));
    } else {
      snprintf(line0, len0, "     БЛОКИРОВКА");
    }
    return;
  }

  if (s_screen == UI_CW_WPM_BIG) {
    snprintf(line0, len0, " СКОРОСТЬ КЛЮЧА WPM");
    snprintf(big_txt, big_len, "   %2u   ", (unsigned)keyer_wpm());
    return;
  }

  // Главный экран Маяка (s_screen == UI_NORMAL && !keyer_cw_tx_mode() && s_bcn_view == 0)
  if (s_screen == UI_NORMAL && !keyer_cw_tx_mode()) {
    uint32_t wsec = gui_status_wait_sec();
    if (wsec > 0) {
      snprintf(line0, len0, "ЖДЁМ %-4s %8lu", tx_seq_mode_name(), (unsigned long)tx_seq_freq_hz());
      snprintf(big_txt, big_len, "  %02lu:%02lu ", (unsigned long)(wsec / 60UL), (unsigned long)(wsec % 60UL));
      return;
    }
    bool active_tx = (rt.is_transmitting || rt.state == ST_TX_PREPARE || rt.state == ST_TX_ACTIVE);
    if (active_tx) {
      snprintf(line0, len0, "TX %-4s %8lu Hz", tx_seq_mode_name(), (unsigned long)tx_seq_freq_hz());
      oled_get_tx_marquee(big_txt, big_len);
      uint16_t idx = 0, tot = 0;
      gui_status_progress(&idx, &tot);
      uint8_t px = (tot > 0) ? (uint8_t)(((uint32_t)idx * 128UL) / (uint32_t)tot) : 1u;
      *progress_px = (px == 0) ? 1u : px;
      return;
    }
    // Простой (IDLE): крупная частота ближайшей по времени задачи из расписания
    uint32_t f_next = scheduler_next_task_freq_hz();
    if (f_next == 0) f_next = hw_cfg.panel_freq_hz;
    if (f_next > 256000000UL) f_next = 256000000UL;
    uint32_t due = scheduler_next_due_sec();
    const char* be = (rt.active_backend == VFO_BACKEND_SI5351) ? "SI"   :
                     (rt.active_backend == VFO_BACKEND_DDS)    ?
                       ((active_topology == DDS_TOPO_PIO) ? "PDDS" : "DDS") : "--";
    if (due != 0xFFFFFFFFUL) {
      snprintf(line0, len0, "МАЯК %02lu:%02lu      %4s",
               (unsigned long)(due / 60UL), (unsigned long)(due % 60UL), be);
    } else {
      snprintf(line0, len0, "МАЯК НЕТ ЗАДАЧ  %4s", be);
    }
    snprintf(big_txt, big_len, "%8lu", (unsigned long)(f_next / 10UL));
    return;
  }

  f = (s_screen == UI_BCN_TASK_FREQ) ? scheduler_tasks()[s_task_idx].freq_hz : keyer_get_freq_hz();
  if (f > 256000000UL) f = 256000000UL;
  snprintf(big_txt, big_len, "%8lu", (unsigned long)(f / 10UL));
  if (s_screen == UI_BCN_TASK_FREQ) {
    snprintf(line0, len0, "TASK_%02u FREQ (Hz)", (unsigned)s_task_idx);
  } else {
    snprintf(line0, len0, "ТЛГ %s %2uWPM %4uHz",
             keyer_tx() ? "ВКЛ" : "OFF",
             (unsigned)keyer_wpm(), (unsigned)keyer_tone_hz());
  }
  *underline_col = s_cursor_mode ? (int8_t)s_digit_idx : -1;
}

void enc_ui_render_menu(char lines[4][48]) {
  for (uint8_t r = 0; r < 4; r++) lines[r][0] = 0;

  if (s_screen == UI_NORMAL && !keyer_cw_tx_mode() && s_bcn_view > 0) {
    uint8_t tlist[MAX_SCHEDULE_TASKS];
    uint8_t n = bcn_collect_tasks(tlist);
    uint8_t total = (uint8_t)(3 + n);
    if (s_bcn_view >= total) s_bcn_view = 0;

    if (s_bcn_view == 1) {
      uint16_t y; uint8_t mo, d, h, mi, se, wd;
      static const char* kWd[7] = { "ПН", "ВТ", "СР", "ЧТ", "ПТ", "СБ", "ВС" };
      snprintf(lines[0], 48, "[2/%u] ЧАСЫ UTC %s", (unsigned)total, s_locked ? "[L]" : "");
      if (rtc_get_datetime(&y, &mo, &d, &h, &mi, &se, &wd)) {
        snprintf(lines[1], 48, "Время: %02u:%02u:%02u UTC", (unsigned)h, (unsigned)mi, (unsigned)se);
        snprintf(lines[2], 48, "Дата : %04u-%02u-%02u %s", (unsigned)y, (unsigned)mo, (unsigned)d,
                 kWd[(wd >= 1 && wd <= 7) ? (wd - 1) : 0]);
        snprintf(lines[3], 48, "GPS  : %s", gps_has_fix() ? "SYNC OK" : (hw_cfg.pin_gps_rx >= 0 ? "ПОИСК..." : "ВЫКЛ"));
      } else {
        snprintf(lines[1], 48, "Время RTC не задано");
        snprintf(lines[2], 48, "Установите в меню");
      }
      return;
    }

    if (s_bcn_view == 2) {
      int16_t t10 = sensors_temp_x10();
      snprintf(lines[0], 48, "[3/%u] ТЕЛЕМЕТРИЯ", (unsigned)total);
      if (t10 != INT16_MIN)
        snprintf(lines[1], 48, "%s T:%s%d.%dC", tx_cfg.callsign.c_str(),
                 (t10 < 0 ? "-" : "+"), (int)(abs(t10) / 10), (int)(abs(t10) % 10));
      else
        snprintf(lines[1], 48, "%s Temp: N/A", tx_cfg.callsign.c_str());
      snprintf(lines[2], 48, "LOC:%s GL:%s", tx_cfg.qth.c_str(), gps_locator_str());
      snprintf(lines[3], 48, "GPS:%s", gps_coords_str());
      return;
    }

    // Карточка задачи TX.TXT (s_bcn_view >= 3)
    uint8_t ti = tlist[s_bcn_view - 3];
    TaskItem* t = &scheduler_tasks()[ti];
    snprintf(lines[0], 48, "[%u/%u] TASK_%02u %s",
             (unsigned)(s_bcn_view + 1), (unsigned)total, (unsigned)ti, t->active ? "ВКЛ" : "ВЫКЛ");
    snprintf(lines[1], 48, "%s %lu Hz", mode_to_tx_str(t->mode), (unsigned long)t->freq_hz);
    if (t->is_next)
      snprintf(lines[2], 48, "Запуск: NEXT (S%u)", (unsigned)t->interval_sec);
    else if (t->interval_sec)
      snprintf(lines[2], 48, "Пауза : %u сек", (unsigned)t->interval_sec);
    else
      snprintf(lines[2], 48, "Сетка : %u мин", (unsigned)t->interval_min);
    bool tx_busy = (rt.is_transmitting || rt.state == ST_TX_PREPARE || rt.state == ST_TX_ACTIVE);
    snprintf(lines[3], 48, "%s", tx_busy ? "TX... Клик -> СТОП" : "Клик -> ПУСК СЕЙЧАС");
    return;
  }

  if (s_screen == UI_CW_LIST || s_screen == UI_CW_EDIT) {
    snprintf(lines[0], 48, "=== МЕНЮ CW %s ===", s_locked ? "[LOCK]" : "");
    uint8_t top = (s_menu_idx >= 3) ? (s_menu_idx - 2) : 0;
    for (uint8_t r = 0; r < 3; r++) {
      uint8_t idx = top + r;
      if (idx >= M_CW_COUNT) break;
      char m = (idx == s_menu_idx) ? ((s_screen == UI_CW_EDIT) ? '*' : '>') : ' ';
      if (idx == M_CW_WPM)    snprintf(lines[r + 1], 48, "%cСкорость: %u WPM", m, (unsigned)keyer_wpm());
      if (idx == M_CW_TONE)   snprintf(lines[r + 1], 48, "%cТон: %u Hz", m, (unsigned)keyer_tone_hz());
      if (idx == M_CW_MODE)   snprintf(lines[r + 1], 48, "%cРежим: %s", m, key_mode_label(keyer_mode()));
      if (idx == M_CW_WEIGHT) snprintf(lines[r + 1], 48, "%cВес: %u%%", m, (unsigned)hw_cfg.key_weight);
      if (idx == M_CW_BAND)   snprintf(lines[r + 1], 48, "%cДиапаз: %s", m, kQrpBands[s_band_idx].name);
    }
    return;
  }

  // Отрисовка корневого меню с прокруткой и экрана
  if (s_screen == UI_BCN_ROOT) {
    snprintf(lines[0], 48, "=== МЕНЮ МАЯКА %s", s_locked ? "[L]" : "");
    const char* items[M_BCN_COUNT] = {
      "Расписание (TX.TXT)",
      "Часы и дата (RTC)",
      "Ручной пуск задачи",
      "Инфо / Телеметрия"
    };
    uint8_t top = (s_menu_idx >= 3) ? (s_menu_idx - 2) : 0;
    for (uint8_t r = 0; r < 3; r++) {
      uint8_t idx = top + r;
      if (idx >= M_BCN_COUNT) break;
      snprintf(lines[r + 1], 48, "%c%s", (idx == s_menu_idx) ? '>' : ' ', items[idx]);
    }
    return;
  }

  if (s_screen == UI_BCN_INFO) {
    int16_t t10 = rtc_temperature_x10();
    snprintf(lines[0], 48, "=== ИНФО МАЯКА ===");
    snprintf(lines[1], 48, "Call: %s", tx_cfg.callsign.c_str());
    snprintf(lines[2], 48, "QTH : %s", tx_cfg.qth.c_str());
    if (t10 != INT16_MIN)
      snprintf(lines[3], 48, "Temp: %d.%d C", (int)(t10 / 10), (int)(abs(t10) % 10));
    else
      snprintf(lines[3], 48, "Temp: N/A");
    return;
  }


  if (s_screen == UI_BCN_TASKS || s_screen == UI_BCN_RUN_LIST) {
    snprintf(lines[0], 48, "%s", (s_screen == UI_BCN_RUN_LIST) ? "== ПУСК ЗАДАЧИ ==" : "== ЗАДАЧИ TX.TXT ==");
    uint8_t top = (s_menu_idx >= 3) ? (s_menu_idx - 2) : 0;
    TaskItem* tasks = scheduler_tasks();
    for (uint8_t r = 0; r < 3; r++) {
      uint8_t idx = top + r;
      if (idx >= MAX_SCHEDULE_TASKS) break;
      TaskItem* t = &tasks[idx];
      char m = (idx == s_menu_idx) ? '>' : ' ';
      if (t->freq_hz == 0)
        snprintf(lines[r + 1], 48, "%c%02u: [+ Новая задача]", m, (unsigned)idx);
      else
        snprintf(lines[r + 1], 48, "%c%02u %s %s %lu", m, (unsigned)idx,
                 t->active ? "+" : "-", mode_to_tx_str(t->mode), (unsigned long)(t->freq_hz / 1000UL));
    }
    return;
  }

  if (s_screen == UI_BCN_TASK_FIELDS || s_screen == UI_BCN_TASK_EDIT) {
    TaskItem* t = &scheduler_tasks()[s_task_idx];
    snprintf(lines[0], 48, "TASK_%02u %s", (unsigned)s_task_idx, (s_screen == UI_BCN_TASK_EDIT) ? "[ПРАВКА]" : "");
    uint8_t top = (s_field_idx >= 3) ? (s_field_idx - 2) : 0;
    for (uint8_t r = 0; r < 3; r++) {
      uint8_t f = top + r;
      if (f >= TF_COUNT) break;
      char m = (f == s_field_idx) ? ((s_screen == UI_BCN_TASK_EDIT) ? '*' : '>') : ' ';
      switch (f) {
        case TF_ACTIVE: snprintf(lines[r + 1], 48, "%cСтатус: %s", m, t->active ? "ВКЛ" : "ВЫКЛ"); break;
        case TF_MODE:   snprintf(lines[r + 1], 48, "%cМода: %s", m, mode_to_tx_str(t->mode)); break;
        case TF_PARAM:  snprintf(lines[r + 1], 48, "%cПодмода/WPM: %u", m, (unsigned)t->param); break;
        case TF_FREQ:   snprintf(lines[r + 1], 48, "%cЧаст: %lu Hz", m, (unsigned long)t->freq_hz); break;
        case TF_TRIG:   snprintf(lines[r + 1], 48, "%cЗапуск: %s", m, t->is_next ? "NEXT" : (t->days ? "Будни" : "DAILY")); break;
        case TF_START:  snprintf(lines[r + 1], 48, "%cСтарт: %02u:%02u", m, (unsigned)t->start_hour, (unsigned)t->start_min); break;
        case TF_END:    snprintf(lines[r + 1], 48, "%cСтоп : %02u:%02u", m, (unsigned)t->end_hour, (unsigned)t->end_min); break;
        case TF_IVL:
          if (t->interval_sec) snprintf(lines[r + 1], 48, "%cИнтерв: S%u сек", m, (unsigned)t->interval_sec);
          else                 snprintf(lines[r + 1], 48, "%cИнтерв: %u мин", m, (unsigned)t->interval_min);
          break;
        case TF_TEXT:
          snprintf(lines[r + 1], 48, "%cТекст: %.12s", m, s_edit_msg[0] ? s_edit_msg : "[MSG]");
          break;
        default: break;
      }
    }
    return;
  }

  if (s_screen == UI_BCN_TASK_TEXT) {
    snprintf(lines[0], 48, "ТЕКСТ T_%02u %s", (unsigned)s_task_idx, s_msg_char_edit ? "[СИМВ]" : "[ПОЗ]");
    uint8_t win = (s_msg_pos >= 16) ? (s_msg_pos - 15) : 0;
    snprintf(lines[1], 48, "%.20s", s_edit_msg + win);
    memset(lines[2], ' ', 21);
    lines[2][21] = 0;
    if (s_msg_pos >= win && (s_msg_pos - win) < 20) lines[2][s_msg_pos - win] = '^';
    snprintf(lines[3], 48, "Клик:симв Удерж:выход");
    return;
  }

  if (s_screen == UI_BCN_RTC_EDIT) {
    static const char* kWd[7] = { "ПН", "ВТ", "СР", "ЧТ", "ПТ", "СБ", "ВС" };
    snprintf(lines[0], 48, "=== ЧАСЫ (RTC) ===");
    snprintf(lines[1], 48, "%04u-%02u-%02u (%s)", (unsigned)s_rtc_y, (unsigned)s_rtc_mo, (unsigned)s_rtc_d,
             kWd[(s_rtc_wd >= 1 && s_rtc_wd <= 7) ? (s_rtc_wd - 1) : 0]);
    snprintf(lines[2], 48, "%02u:%02u:%02u UTC", (unsigned)s_rtc_h, (unsigned)s_rtc_mi, (unsigned)s_rtc_se);
    static const char* kF[8] = { "Год", "Месяц", "День", "Часы", "Минуты", "Секунды", "День нед.", "[ЗАПИСАТЬ]" };
    snprintf(lines[3], 48, ">%s", kF[s_rtc_field < 8 ? s_rtc_field : 7]);
  }
}

