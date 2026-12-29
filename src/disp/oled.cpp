// ============================================================================  
// src/disp/oled.cpp — SSD1306 128x32, аппаратный I2C, реализация DispEngine.  
// Порт af_oled.cpp (RP2040_audio_dsp): bit-bang -> TwoWire, big-режим удалён,  
// статус-строка — состояние маяка вместо DSP.  
// ============================================================================  
  
#include "oled.h"
#include "../beacon_state.h"
#include "../board_init.h"
#include "../vfo/vfo_iface.h"
#include "../vfo/vfo.h"
#include "../vfo/vfo_pdds.h"
#include "../modes/rtty.h"
#include "../trx/tx_seq.h"
#include "../ui/enc_ui.h"
#include "../ui/gui_status.h"
#include "../keyer.h"
#include "../fonts/font5x7.h"
#include "../fonts/big_font.h"
#include <Wire.h>

static char    s_big_prev[36];
static int8_t  s_ul_prev     = -2;
static uint8_t s_prog_prev   = 255;
static bool    s_big_active  = false;

// Кольцевой буфер бегущей строки эфира (UTF-8) для крупного экрана Маяка
static char     s_tx_marq[128];
static uint8_t  s_tx_marq_len = 0;
static uint32_t s_tx_marq_ms  = 0;
  
// ---------------------------------------------------------------------------  
// Состояние  
// ---------------------------------------------------------------------------  

// ===========================================================================
// НАСТРОЙКИ АВТОМАТИЧЕСКОЙ ЯРКОСТИ OLED (в одном месте)
// ===========================================================================
static const uint8_t  OLED_DIM_CONTRAST   = 8u;      // дежурная яркость (сильное затухание, 0..255)
static const uint8_t  OLED_FULL_CONTRAST  = 255u;     // полная яркость при активности (100%)
static const uint32_t OLED_DIM_TIMEOUT_MS = 10000UL;  // время до снижения яркости, мс
// ===========================================================================

static bool     oled_ok;  
static uint8_t  oled_dirty_pages;   // битовая маска грязных страниц 0..3 (0x0F = все 4)
static TwoWire* s_wire;  
static uint8_t  s_wire_no;
static uint8_t  s_sda;
static uint8_t  s_scl;
static uint8_t  s_addr;  

static uint8_t  s_cur_contrast  = 0xFF;
static uint32_t s_last_act_ms   = 0;

bool oled_get_pins(uint8_t* sda, uint8_t* scl) {
  if (!oled_ok || s_sda == 0xFF || s_scl == 0xFF) return false;
  if (sda) *sda = s_sda;
  if (scl) *scl = s_scl;
  return true;
}

void oled_notify_activity(void) {
  s_last_act_ms = millis();
}


static char     oled_lines[OLED_ROWS][OLED_COLS + 1];  
static uint8_t  oled_col;  
static uint8_t  oled_utf8_hi;  
static char     oled_status_prev[OLED_COLS];  
static char     oled_status1_prev[OLED_COLS];  
  
// Override служебной строки (msg_status): текст + дедлайн возврата к статусу  
static char     oled_ovr[OLED_COLS + 1];  
static uint32_t oled_ovr_until;  
static uint64_t oled_slot_until_us;  

void disp_tx_begin(void) {
  if (!oled_ok) return;
  for (uint8_t r = 2; r < OLED_ROWS; r++) {
    memset(oled_lines[r], ' ', OLED_COLS);
    oled_lines[r][OLED_COLS] = '\0';
  }
  oled_col = 0;
  oled_utf8_hi = 0;
  oled_slot_until_us = 0;
  memset(s_tx_marq, ' ', 8);
  s_tx_marq[8] = 0;
  s_tx_marq_len = 8;
  s_tx_marq_ms = millis();
  oled_dirty_pages |= 0x0Eu;
}

void disp_tx_slot_us(uint32_t dur_us) {
  if (dur_us >= 12000UL) {
    oled_slot_until_us = time_us_64() + (uint64_t)(dur_us - 6000UL);
  }
}

static bool s_oled_owns_bus = false;

// Возврат пинов и частоты шины перед отрисовкой кадра (если Wire/Wire1 делится с RTC/Si5351)
static void oled_bus_restart(void) {
  if (!s_wire) return;
  s_wire->end();
  s_wire->setSDA(s_sda);
  s_wire->setSCL(s_scl);
  s_wire->begin();
  s_wire->setClock(400000);
  s_wire->setTimeout(50);
  s_oled_owns_bus = true;
}
  
// ---------------------------------------------------------------------------  
// SSD1306 primitives (аппаратный I2C, чанки <= 16 байт под TX-буфер TwoWire)  
// ---------------------------------------------------------------------------  
static bool oled_cmd(uint8_t c) {  
  s_wire->beginTransmission(s_addr);  
  s_wire->write(0x00);                    // Co=0, D/C=0 — команда  
  s_wire->write(c);  
  return s_wire->endTransmission() == 0;  
}  
  
static void oled_data(const uint8_t* d, uint16_t n) {  
  while (n > 0) {
    uint16_t chunk = (n > 16u) ? 16u : n;
    s_wire->beginTransmission(s_addr);  
    s_wire->write(0x40);                  // Co=0, D/C=1 — данные  
    for (uint16_t i = 0; i < chunk; i++) s_wire->write(*d++);  
    s_wire->endTransmission();  
    n -= chunk;
  }
}  
  
// ---------------------------------------------------------------------------  
// Рендер одной страницы текстового буфера -> GDDRAM (page 0..3, ~3.5 мс на I2C)  
// ---------------------------------------------------------------------------  
static void oled_render_page(uint8_t page) {  
  oled_cmd(0x20); oled_cmd(0x02);
  oled_cmd(0xB0 + page);
  oled_cmd(0x00);  
  oled_cmd(0x10);  
  uint8_t buf[OLED_W];  
  for (uint8_t col = 0; col < OLED_COLS; col++) {  
    uint8_t c = (uint8_t)oled_lines[page][col];  
    const uint8_t* g;  
    if (c >= 0x80 && c < 0x80 + 66)  g = FONT5x7_RU[c - 0x80];  
    else if (c >= 0x20 && c <= 0x7E) g = FONT5x7[c - 0x20];  
    else                             g = FONT5x7[0];  
    for (uint8_t k = 0; k < 5; k++) buf[col * 6 + k] = g[k];  
    buf[col * 6 + 5] = 0x00;  
  }  
  buf[126] = 0; buf[127] = 0;  
  oled_data(buf, OLED_W);  
}  

static int16_t oled_big_glyph_idx(uint32_t cp) {
  if (cp >= '0' && cp <= '9') return (int16_t)(cp - '0');
  if (cp == '-') return 10;
  for (uint16_t i = 11; i < BIG_FONT_GLYPH_COUNT; i++) {
    if ((uint32_t)kBigFontCodepoints[i] == cp) return (int16_t)i;
  }
  return -1;
}

static void oled_decode_8_cp(const char* utf8, uint32_t out_cp[8]) {
  for (uint8_t i = 0; i < 8; i++) out_cp[i] = 0x20u;
  const uint8_t* p = (const uint8_t*)utf8;
  uint8_t k = 0;
  while (*p && k < 8) {
    uint32_t cp = 0x20u;
    if (*p < 0x80u) { cp = *p++; }
    else if ((*p & 0xE0u) == 0xC0u && p[1]) {
      cp = ((uint32_t)(p[0] & 0x1Fu) << 6) | (uint32_t)(p[1] & 0x3Fu);
      p += 2;
    } else if ((*p & 0xF0u) == 0xE0u && p[1] && p[2]) {
      cp = ((uint32_t)(p[0] & 0x0Fu) << 12) | ((uint32_t)(p[1] & 0x3Fu) << 6) | (uint32_t)(p[2] & 0x3Fu);
      p += 3;
    } else { p++; continue; }
    out_cp[k++] = cp;
  }
}

// Вспомогательный рендер одной страницы (1..3) крупных символов 16x24 + 1-пиксельный прогресс-бар внизу
static void oled_render_big_page(uint8_t page, const char* big_utf8, int8_t ul_col, uint8_t prog_px) {
  static const uint8_t kDigitX[8] = { 0, 15, 30, 49, 64, 79, 98, 113 };
  uint32_t cps[8];
  oled_decode_8_cp(big_utf8, cps);

  oled_cmd(0x20); oled_cmd(0x02);
  oled_cmd(0xB0 + page);
  oled_cmd(0x00);
  oled_cmd(0x10);
  uint8_t buf[OLED_W];
  memset(buf, 0x00, sizeof(buf));
  for (uint8_t i = 0; i < 8; i++) {
    uint8_t x0 = kDigitX[i];
    int16_t gi = oled_big_glyph_idx(cps[i]);
    if (gi >= 0) {
      // Для бегущей строки (prog_px > 0) используем kBigFont, для частоты — жирные цифры kBigDigits16x24
      const uint8_t (*glyph)[3] = (prog_px == 0 && gi < 10) ? kBigDigits16x24[gi] : kBigFont[gi];
      for (uint8_t col = 0; col < 15; col++) {
        uint32_t g24 = (uint32_t)glyph[col][0] |
                       ((uint32_t)glyph[col][1] << 8) |
                       ((uint32_t)glyph[col][2] << 16);
        if ((int8_t)i == ul_col) g24 >>= 2;      // активную цифру приподнимаем на 2 px над курсором
        else if (prog_px > 0)    g24 >>= 1;      // при прогресс-баре приподнимаем текст на 1 px от нижней линии
        buf[x0 + col] = (uint8_t)((g24 >> ((page - 1) * 8)) & 0xFFu);
      }
    }
    if (page == 3 && (int8_t)i == ul_col) {
      for (uint8_t col = 0; col < 14; col++) {
        buf[x0 + col] |= 0xC0u;
      }
    }
  }
  if (page == 3 && prog_px > 0) {
    uint8_t lim = (prog_px > OLED_W) ? OLED_W : prog_px;
    for (uint8_t x = 0; x < lim; x++) buf[x] |= 0x80u; // нижняя линия толщиной 1 пиксель
  }
  oled_data(buf, OLED_W);
}
  
// ---------------------------------------------------------------------------  
// UTF-8 -> кодировка буфера (кириллица = 0x80+index), запись в строку row  
// ---------------------------------------------------------------------------  
static void oled_write_row(uint8_t row, const char* s) {  
  memset(oled_lines[row], ' ', OLED_COLS);  
  oled_lines[row][OLED_COLS] = '\0';  
  uint8_t col = 0, hi = 0;  
  for (const char* p = s; *p && col < OLED_COLS; p++) {  
    uint8_t b = (uint8_t)*p;  
    char c = (char)b;  
    if (hi) {  
      uint8_t h = hi; hi = 0;  
      if (h == 0xD0 && b >= 0x90 && b <= 0xBF)      c = (char)(0x80 + (b - 0x90));  
      else if (h == 0xD1 && b >= 0x80 && b <= 0x8F) c = (char)(0x80 + 16 + (b - 0x80));  
      else if (h == 0xD0 && b == 0x81)              c = (char)(0x80 + 64);  
      else if (h == 0xD1 && b == 0x91)              c = (char)(0x80 + 65);  
      else continue;  
    } else if (b == 0xD0 || b == 0xD1) { hi = b; continue; }  
    oled_lines[row][col++] = c;  
  }  
}  
  
// ---------------------------------------------------------------------------  
// Строка 0: override (msg_status) или постоянный статус автомата  
// ---------------------------------------------------------------------------  
static void oled_build_status(void) {  
  char line0[48];  
  char line1[48];
  line1[0] = 0;

  bool active_tx = (rt.is_transmitting || rt.state == ST_TX_PREPARE || rt.state == ST_TX_ACTIVE);

  if (oled_ovr[0] && (int32_t)(millis() - oled_ovr_until) < 0) {  
    strncpy(line0, oled_ovr, sizeof(line0) - 1);  
    line0[sizeof(line0) - 1] = 0;  
  } else if (keyer_cw_tx_mode() || (rt.tx_owner == TX_OWNER_KEY && active_tx)) {
    oled_ovr[0] = 0;
    keyer_status_lines(line0, sizeof(line0), line1, sizeof(line1));
  } else if (tx_seq_freq_hz() > 0) {
    oled_ovr[0] = 0;
    tx_seq_status_lines(active_tx, line0, sizeof(line0), line1, sizeof(line1));
  } else {  

    oled_ovr[0] = 0;  
    static const char* st_names[] = {  
      "INIT","TEST","IDLE","MEAS","LOG","CFG","PREP","TX","STOP","SLP","ERR"  
    };  
    const char* st = (rt.state < ST_COUNT) ? st_names[rt.state] : "?";  
    const char* be = (rt.active_backend == VFO_BACKEND_DDS)    ? "DDS"  
                   : (rt.active_backend == VFO_BACKEND_SI5351) ? "SI"  
                   : "--";  
    snprintf(line0, sizeof(line0), "OFF %s %s", st, be);  
    snprintf(line1, sizeof(line1), "Standby");
  }  

  oled_write_row(0, line0);  
  if (memcmp(oled_lines[0], oled_status_prev, OLED_COLS) != 0) {  
    memcpy(oled_status_prev, oled_lines[0], OLED_COLS);  
    oled_dirty_pages |= 0x01u;  
  }  

  oled_write_row(1, line1);
  if (memcmp(oled_lines[1], oled_status1_prev, OLED_COLS) != 0) {
    memcpy(oled_status1_prev, oled_lines[1], OLED_COLS);
    oled_dirty_pages |= 0x02u;
  }
}  
  
// ---------------------------------------------------------------------------  
// Реализация DispEngine  
// ---------------------------------------------------------------------------  
void oled_get_tx_marquee(char* out_utf8, size_t out_len) {
  if (!out_utf8 || out_len == 0) return;
  if (s_tx_marq_len == 0) { snprintf(out_utf8, out_len, "        "); return; }
  // Берём последние 8 UTF-8 символов из s_tx_marq
  const uint8_t* s = (const uint8_t*)s_tx_marq;
  size_t total_b = strlen(s_tx_marq);
  size_t pos = total_b;
  uint8_t chars = 0;
  while (pos > 0 && chars < 8) {
    pos--;
    if ((s[pos] & 0xC0u) != 0x80u) chars++;
  }
  strncpy(out_utf8, s_tx_marq + pos, out_len - 1);
  out_utf8[out_len - 1] = 0;
}

static bool eng_init(uint8_t wire_no, uint8_t sda, uint8_t scl, uint8_t addr) {  
  s_wire_no = wire_no;
  s_sda     = sda;
  s_scl     = scl;
  s_wire    = wire_no ? &Wire1 : &Wire;  
  s_addr    = addr;  
  s_wire->end();  
  s_wire->setSDA(sda);  
  s_wire->setSCL(scl);  
  s_wire->begin();  
  s_wire->setClock(400000);               // SSD1306 держит 400 кГц  
  s_wire->setTimeout(50);  
  delay(50);                              // SSD1306 power-up  
  
  // Проверка присутствия: ACK на адрес  
  s_wire->beginTransmission(s_addr);  
  oled_ok = (s_wire->endTransmission() == 0);  
  if (!oled_ok) return false;  
  
  static const uint8_t init_seq[] = {  
    0xAE,       // display off  
    0xD5, 0x80, // clock div  
    0xA8, 0x1F, // multiplex = 31 (32 строки)  
    0xD3, 0x00, // display offset  
    0x40,       // start line 0  
    0x8D, 0x14, // charge pump on  
    0x20, 0x02, // page addressing mode
    0xA1,       // segment remap (flip)  
    0xC8,       // COM scan dec  
    0xDA, 0x02,              // COM pins config (128x32)  
    0x81, OLED_DIM_CONTRAST, // дежурная яркость при старте  
    0xD9, 0xF1,              // precharge  
    0xDB, 0x40, // VCOMH  
    0xA4,       // display from RAM  
    0xA6,       // normal  
    0xAF,       // display on  
  };  
  for (uint8_t i = 0; i < sizeof(init_seq); i++) oled_cmd(init_seq[i]);  
  
  memset(oled_status_prev, 0xFF, sizeof(oled_status_prev)); // первый рендер  
  memset(oled_status1_prev, 0xFF, sizeof(oled_status1_prev));
  oled_ovr[0] = 0;  
  oled_ovr_until = 0;  
  for (uint8_t r = 0; r < OLED_ROWS; r++) {  
    memset(oled_lines[r], ' ', OLED_COLS);  
    oled_lines[r][OLED_COLS] = '\0';  
  }  
  oled_col = 0;  
  oled_dirty_pages = 0x0Fu;  
  s_cur_contrast  = OLED_DIM_CONTRAST;
  s_last_act_ms   = 0;
  s_oled_owns_bus = true;
  return true;  
}  
  
static void eng_poll(void) {
  if (!oled_ok) return;

  uint8_t target_contrast = (s_last_act_ms != 0 && (uint32_t)(millis() - s_last_act_ms) < OLED_DIM_TIMEOUT_MS)
                            ? OLED_FULL_CONTRAST
                            : OLED_DIM_CONTRAST;
  bool shared_bus = (device_DS[0] == 1 && device_DS[1] == s_wire_no && (device_DS[2] != s_sda || device_DS[3] != s_scl)) ||
                    (device_SI[0] == 1 && device_SI[1] == s_wire_no && (device_SI[2] != s_sda || device_SI[3] != s_scl));

  if (target_contrast != s_cur_contrast) {
    bool si_tx = (rt.is_transmitting && rt.active_backend == VFO_BACKEND_SI5351);
    if (true) {
      if (shared_bus) oled_bus_restart();
      oled_cmd(0x81);
      oled_cmd(target_contrast);
      s_cur_contrast = target_contrast;
      if (si_tx && device_SI[0] == 1 && device_SI[1] == s_wire_no) {
        s_wire->end();
        s_wire->setSDA(device_SI[2]);
        s_wire->setSCL(device_SI[3]);
        s_wire->begin();
        s_wire->setClock(400000);
        s_oled_owns_bus = false;
      }
    }
  }


  static bool s_was_enc_ui = false;
  static char prev_menu[4][OLED_COLS];

  if (enc_ui_owns_oled()) {
    s_was_enc_ui = true;

    if (enc_ui_is_big_freq()) {
      char l0[48];
      char btxt[36];
      int8_t ul = -1;
      uint8_t prog = 0;
      enc_ui_render_big_freq(l0, sizeof(l0), btxt, sizeof(btxt), &ul, &prog);
      oled_write_row(0, l0);
      if (memcmp(oled_lines[0], oled_status_prev, OLED_COLS) != 0) {
        memcpy(oled_status_prev, oled_lines[0], OLED_COLS);
        oled_dirty_pages |= 0x01u;
      }
      if (!s_big_active || strcmp(btxt, s_big_prev) != 0 || ul != s_ul_prev || prog != s_prog_prev) {
        s_big_active = true;
        strncpy(s_big_prev, btxt, sizeof(s_big_prev) - 1);
        s_big_prev[sizeof(s_big_prev) - 1] = 0;
        s_ul_prev = ul;
        s_prog_prev = prog;
        oled_dirty_pages |= 0x0Eu;
      }
    } else {
      if (s_big_active) {
        s_big_active = false;
        memset(prev_menu, 0xFF, sizeof(prev_menu));
        oled_dirty_pages |= 0x0Fu;
      }
      char mlines[4][48];
      enc_ui_render_menu(mlines);
      for (uint8_t r = 0; r < OLED_ROWS; r++) {
        oled_write_row(r, mlines[r]);
        if (memcmp(oled_lines[r], prev_menu[r], OLED_COLS) != 0) {
          memcpy(prev_menu[r], oled_lines[r], OLED_COLS);
          oled_dirty_pages |= (uint8_t)(1u << r);
        }
      }
      // Синхронизируем кэш статуса, чтобы при выходе из меню экран обновился полностью
      memset(oled_status_prev, 0xFF, sizeof(oled_status_prev));
      memset(oled_status1_prev, 0xFF, sizeof(oled_status1_prev));
    }
  } else {
    if (s_big_active || s_was_enc_ui) {
      s_big_active = false;
      s_was_enc_ui = false;
      s_last_act_ms = millis(); // форсируем мгновенную очистку всех 4 страниц за один кадр
      memset(prev_menu,         0xFF, sizeof(prev_menu));
      memset(oled_status_prev,  0xFF, sizeof(oled_status_prev));
      memset(oled_status1_prev, 0xFF, sizeof(oled_status1_prev));
      for (uint8_t r = 2; r < OLED_ROWS; r++) {
        memset(oled_lines[r], ' ', OLED_COLS);
        oled_lines[r][OLED_COLS] = '\0';
      }
      oled_col = 0;
      oled_dirty_pages = 0x0Fu;
    }
    oled_build_status();
  }

  if (!oled_dirty_pages) return;

  bool fast_enc = enc_ui_owns_oled();
  bool si_tx    = (rt.is_transmitting && rt.active_backend == VFO_BACKEND_SI5351);
  // Разрешаем мгновенную перерисовку при любом недавнем действии или выходе из ТЛГ/меню
  bool enc_just_used = fast_enc || (s_last_act_ms != 0 && (uint32_t)(millis() - s_last_act_ms) < 500UL);
  uint8_t render_mask = oled_dirty_pages;

  if (rt.state == ST_TX_ACTIVE || si_tx) {
    bool cw_win   = !vfo_is_keyed();
    bool rtty_win = rtty_display_window_ok();
    bool slot_win = (oled_slot_until_us != 0 && time_us_64() < oled_slot_until_us);
    if (!enc_just_used && !cw_win && !rtty_win && !slot_win) return;
    oled_slot_until_us = 0;
  }

  if (shared_bus) {
    oled_bus_restart();
  }

  for (uint8_t page = 0; page < OLED_ROWS; page++) {
    if (render_mask & (1u << page)) {
      oled_dirty_pages &= ~(1u << page);
      if (s_big_active && page >= 1) {
        oled_render_big_page(page, s_big_prev, s_ul_prev, s_prog_prev);
      } else {
        oled_render_page(page);
      }
      if (!enc_just_used) break;
    }
  }

  // Если шина Wire1 общая с Si5351 и идёт передача — сразу возвращаем пины синтезатору
  if (si_tx && device_SI[0] == 1 && device_SI[1] == s_wire_no) {
    s_wire->end();
    s_wire->setSDA(device_SI[2]);
    s_wire->setSCL(device_SI[3]);
    s_wire->begin();
    s_wire->setClock(400000);
    s_oled_owns_bus = false;
  }
}
  
static void eng_putc(char c) {  
  if (!oled_ok) return;  
  uint8_t b = (uint8_t)c;  
  // Добавляем символ в бегущую строку крупного экрана Маяка (сохраняем UTF-8)
  if (b >= 0x20u) {
    if (s_tx_marq_len + 2 >= sizeof(s_tx_marq)) {
      size_t skip = 1;
      while (skip < s_tx_marq_len && ((uint8_t)s_tx_marq[skip] & 0xC0u) == 0x80u) skip++;
      memmove(s_tx_marq, s_tx_marq + skip, s_tx_marq_len - skip + 1);
      s_tx_marq_len = (uint8_t)(s_tx_marq_len - skip);
    }
    s_tx_marq[s_tx_marq_len++] = c;
    s_tx_marq[s_tx_marq_len] = 0;
    s_tx_marq_ms = millis();
  }
  if (oled_utf8_hi) {  
    uint8_t hi = oled_utf8_hi; oled_utf8_hi = 0;  
    if (hi == 0xD0 && b >= 0x90 && b <= 0xBF)      c = (char)(0x80 + (b - 0x90));  
    else if (hi == 0xD1 && b >= 0x80 && b <= 0x8F) c = (char)(0x80 + 16 + (b - 0x80));  
    else if (hi == 0xD0 && b == 0x81)              c = (char)(0x80 + 64);  
    else if (hi == 0xD1 && b == 0x91)              c = (char)(0x80 + 65);  
    else return;  
  } else if (b == 0xD0 || b == 0xD1) {  
    oled_utf8_hi = b; return;  
  }  
  if (c == '\n' || oled_col >= OLED_COLS) {  
    memcpy(oled_lines[2], oled_lines[3], OLED_COLS + 1);  
    memset(oled_lines[3], ' ', OLED_COLS);  
    oled_lines[3][OLED_COLS] = '\0';  
    oled_col = 0;  
    oled_dirty_pages |= 0x0Cu;            // скролл только строк 2..3 (строки 0..1 — статус)
    if (c == '\n') return;  
  }  
  oled_lines[3][oled_col++] = c;  
  oled_dirty_pages |= (1u << 3);          // изменилась только строка 3
}  
  
static void eng_text(uint8_t row, const char* s) {  
  if (!oled_ok || row >= OLED_ROWS) return;  
  oled_write_row(row, s);  
  oled_dirty_pages |= (1u << row);  
}  
  
static void eng_status(const char* s) {  
  if (!oled_ok) return;  
  strncpy(oled_ovr, s, OLED_COLS);  
  oled_ovr[OLED_COLS] = 0;  
  oled_ovr_until = millis() + 3000;       // 3 с поверх статуса  
}  
  
static void eng_clear(void) {  
  if (!oled_ok) return;  
  for (uint8_t r = 0; r < OLED_ROWS; r++) {  
    memset(oled_lines[r], ' ', OLED_COLS);  
    oled_lines[r][OLED_COLS] = '\0';  
  }  
  oled_col = 0;  
  oled_dirty_pages = 0x0Fu;  
}  
  
static bool eng_present(void) { return oled_ok; }  
  
static const DispEngine s_oled_engine = {  
  eng_init, eng_poll, eng_putc, eng_text, eng_status, eng_clear, eng_present,  
  OLED_ROWS, OLED_COLS  
};  
  
const DispEngine* disp_engine_oled(void) { return &s_oled_engine; }

