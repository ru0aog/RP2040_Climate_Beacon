// ============================================================================
// src/modes/sstv.cpp — реализация VIS-заголовков, развёртки 18 стандартов и оверлея SSTV
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "mode_iface.h"
#include "sstv.h"
#include "../vfo/vfo_iface.h"
#include "../vfo/vfo.h"
#include "../diagnostics.h"
#include "../beacon_state.h"
#include "../disp/disp.h"
#include "../led.h"
#include "../ui/gui_status.h"
#include "../storage/flash_store.h"
#include "../vfo/si5351_driver.h"
#include "../watchdog.h"
#include "../fonts/font5x7.h"
#include "sstv_pics.h"
#include <string.h>
#include <ctype.h>

// Сетка 177 тонов (uint8_t!) с шагом 6.25 Гц от 1200 Гц (тон 0) до 2300 Гц (тон 176)
#define SSTV_NTONES       177
#define SSTV_STEP_MHZ     6250ULL
#define SSTV_BASE_OFF_MHZ (-700000LL) // тон 0 = freq - 700 Гц (1200 Гц Sync)
#define TONE_SYNC         0           // 1200 Гц
#define TONE_VIS0         16          // 1300 Гц
#define TONE_BLACK        48          // 1500 Гц (Porch / 0%)
#define TONE_WHITE        176         // 2300 Гц (100%, 128 градаций)

enum SstvSub : uint8_t {
  SSTV_R36   = 0,
  SSTV_R72   = 1,
  SSTV_PD120 = 2,
  SSTV_PD160 = 3,
  SSTV_PD180 = 4,
  SSTV_PD240 = 5,
  SSTV_PD290 = 6,
  SSTV_P3    = 7,
  SSTV_M1    = 8,
  SSTV_M2    = 9,
  SSTV_S1    = 10,
  SSTV_S2    = 11,
  SSTV_SDX   = 12,
  SSTV_PD50  = 13,
  SSTV_PD90  = 14,
  SSTV_SC180 = 15,
  SSTV_BW8   = 16,
  SSTV_BW12  = 17,
};

struct SstvSpec {
  uint8_t  vis;
  uint16_t width;
  uint16_t height;
  uint32_t sync_us;
  uint32_t porch_us;
  uint32_t sep_us;
  uint32_t chan_us;    // длительность одного канала (width пикселей)
  uint32_t chroma_us;  // для Robot: длительность канала цветности
};

static const SstvSpec kSpecs[18] = {
  { 8,    320, 240,  9000, 3000, 4500,  88000, 44000 }, // Robot 36
  { 12,   320, 240,  9000, 3000, 4500, 138000, 69000 }, // Robot 72
  { 95,   640, 496, 20000, 2080,    0, 121600,     0 }, // PD 120 (640x496 HD, 126 с)
  { 98,   512, 400, 20000, 2080,    0, 195584,     0 }, // PD 160 (512x400, 161 с)
  { 96,   640, 496, 20000, 2000,    0, 183040,     0 }, // PD 180 (640x496 HD, 187 с)
  { 97,   640, 496, 20000, 2000,    0, 244480,     0 }, // PD 240 (640x496 HD, 248 с)
  { 94,   800, 616, 20000, 2080,    0, 228800,     0 }, // PD 290 (800x616 HD, 290 с)
  { 113,  640, 496,  5200, 2100, 1040, 133333,     0 }, // Pasokon P3 (640x496 HD, 203 с)
  { 44,   320, 256,  4862,  572,  572, 146432,     0 }, // Martin M1
  { 40,   320, 256,  4862,  572,  572,  73216,     0 }, // Martin M2
  { 60,   320, 256,  9000, 1500, 1500, 138240,     0 }, // Scottie S1
  { 56,   320, 256,  9000, 1500, 1500,  88064,     0 }, // Scottie S2
  { 76,   320, 256,  9000, 1500, 1500, 345600,     0 }, // Scottie DX
  { 93,   320, 256, 20000, 2080,    0,  91520,     0 }, // PD 50 (пары строк)
  { 99,   320, 256, 20000, 2080,    0, 170240,     0 }, // PD 90 (пары строк)
  { 55,   320, 256,  5522,  500,    0, 235000,     0 }, // Wraase SC2-180 (R -> G -> B)
  { 0x82, 160, 120,  6000,  500,  500,  60000,     0 }, // Robot 8 B/W (VIS 0x82, 67.0 мс/стр)
  { 0x86, 160, 120,  6000, 1000, 1000,  92000,     0 }, // Robot 12 B/W (VIS 0x86, 100.0 мс/стр)
};

static ModeDesc s_desc = {
  .id              = MODE_SSTV,
  .ntones          = SSTV_NTONES,
  .step_mHz        = SSTV_STEP_MHZ,
  .symbol_us       = 450,
  .narrowband      = false,
  .max_msg_len     = 64,
  .base_offset_mHz = SSTV_BASE_OFF_MHZ,
};

static const ModeDesc* sstv_desc(void) { return &s_desc; }

static SstvSub  s_sub        = SSTV_R36;
static bool     s_finished   = true;
static uint64_t s_t0         = 0;
static uint64_t s_elapsed_us = 0; // накопленное время внутри кадра (для точного тайминга без дрейфа)
static uint8_t  s_phase      = 0; // 0=VIS, 1=строки, 2=конец
static uint8_t  s_vis_step   = 0;
static uint16_t s_row        = 0;
static uint8_t  s_substep    = 0; // шаг внутри строки
static uint16_t s_pix        = 0;
static int16_t  s_last_tone  = -1;
static char     s_overlay[36];
static uint8_t  s_pic_id     = 0; // 0=авто (PIC.BMP или #1), 1=Вышка, 2=Спутник, 3=Яги

// Буферы в общем g_mode_scratch (2400 + 800 + 800 = 4000 Б <= 4096 Б, 0 байт статической RAM)
#define s_line_rgb  ((uint8_t*)(g_mode_scratch + 0))       // до 800 * 3 = 2400 Б (текущая строка R,G,B)
#define s_pd_cr     ((uint8_t*)(g_mode_scratch + 2400))    // до 800 Б: усреднённый Cr пары строк PD
#define s_pd_cb     ((uint8_t*)(g_mode_scratch + 3200))    // до 800 Б: усреднённый Cb пары строк PD

static void sstv_render_row(uint16_t y, uint8_t* out_rgb);

static inline bool sstv_is_pd(SstvSub s) {
  return (s == SSTV_PD50 || s == SSTV_PD90 || s == SSTV_PD120 ||
          s == SSTV_PD160 || s == SSTV_PD180 || s == SSTV_PD240 || s == SSTV_PD290);
}

// Предрасчёт усреднённых Cr и Cb по паре строк (y, y+1) без хранения второй полной RGB-строки
static void sstv_prepare_pd_chroma(uint16_t y) {
  uint16_t W = kSpecs[s_sub].width;
  uint16_t H = kSpecs[s_sub].height;
  uint16_t y1 = ((uint16_t)(y + 1u) < H) ? (uint16_t)(y + 1u) : y;
  sstv_render_row(y1, s_line_rgb);
  for (uint16_t x = 0; x < W; x++) {
    uint8_t r = s_line_rgb[x * 3 + 0];
    uint8_t g = s_line_rgb[x * 3 + 1];
    uint8_t b = s_line_rgb[x * 3 + 2];
    int cr = 128 + ((112 * r - 94 * g - 18 * b + 128) >> 8);
    int cb = 128 + ((-38 * r - 74 * g + 112 * b + 128) >> 8);
    s_pd_cr[x] = (uint8_t)(cr < 0 ? 0 : (cr > 255 ? 255 : cr));
    s_pd_cb[x] = (uint8_t)(cb < 0 ? 0 : (cb > 255 ? 255 : cb));
  }
  sstv_render_row(y, s_line_rgb);
  for (uint16_t x = 0; x < W; x++) {
    uint8_t r = s_line_rgb[x * 3 + 0];
    uint8_t g = s_line_rgb[x * 3 + 1];
    uint8_t b = s_line_rgb[x * 3 + 2];
    int cr = 128 + ((112 * r - 94 * g - 18 * b + 128) >> 8);
    int cb = 128 + ((-38 * r - 74 * g + 112 * b + 128) >> 8);
    uint8_t cr0 = (uint8_t)(cr < 0 ? 0 : (cr > 255 ? 255 : cr));
    uint8_t cb0 = (uint8_t)(cb < 0 ? 0 : (cb > 255 ? 255 : cb));
    s_pd_cr[x] = (uint8_t)(((uint16_t)cr0 + s_pd_cr[x]) >> 1);
    s_pd_cb[x] = (uint8_t)(((uint16_t)cb0 + s_pd_cb[x]) >> 1);
  }
}

void sstv_set_submode(uint32_t submode) {
  switch (submode) {
    case 8u:   s_sub = SSTV_BW8;   break;
    case 6u:   s_sub = SSTV_BW12;  break;
    case 72u:  s_sub = SSTV_R72;   break;
    case 50u:  s_sub = SSTV_PD50;  break;
    case 90u:  s_sub = SSTV_PD90;  break;
    case 120u: s_sub = SSTV_PD120; break;
    case 160u: s_sub = SSTV_PD160; break;
    case 181u: s_sub = SSTV_PD180; break;
    case 240u: s_sub = SSTV_PD240; break;
    case 290u: s_sub = SSTV_PD290; break;
    case 3u:   s_sub = SSTV_P3;    break;
    case 1u:   s_sub = SSTV_M1;    break;
    case 2u:   s_sub = SSTV_M2;    break;
    case 11u:  s_sub = SSTV_S1;    break;
    case 12u:  s_sub = SSTV_S2;    break;
    case 76u:  s_sub = SSTV_SDX;   break;
    case 180u: s_sub = SSTV_SC180; break;
    default:   s_sub = SSTV_R36;   break;
  }
}

static inline uint16_t val_to_tone(uint8_t v) {
  return (uint16_t)(TONE_BLACK + (v >> 1));
}

static void set_tone_fast(uint16_t t) {
  if ((int16_t)t == s_last_tone) return;
  s_last_tone = (int16_t)t;
  vfo_tone(t);
}

// Загрузка строки y (0..H-1) с авто-масштабированием под ширину W и высоту H моды
static void sstv_render_row(uint16_t y, uint8_t* out_rgb) {
  uint16_t W = kSpecs[s_sub].width;
  uint16_t H = kSpecs[s_sub].height;
  uint16_t bmp_w = 0, bmp_h = 0;

  if (s_pic_id == 0u && flash_pic_get_info(0, &bmp_w, &bmp_h, nullptr)) {
    const uint8_t* p = flash_pic_xip_ptr(0);
    uint32_t data_off = 54u;
    int32_t h_raw = 0;
    memcpy(&data_off, p + 10, 4);
    memcpy(&h_raw,    p + 22, 4);
    uint32_t stride = (((uint32_t)bmp_w * 3u) + 3u) & ~3u;
    uint16_t sy = (uint16_t)(((uint32_t)y * bmp_h) / H);
    if (sy >= bmp_h) sy = (uint16_t)(bmp_h - 1u);
    uint16_t bmp_row = (h_raw > 0) ? (uint16_t)(bmp_h - 1u - sy) : sy;
    const uint8_t* src = p + data_off + (uint32_t)bmp_row * stride;
    for (uint16_t x = 0; x < W; x++) {
      uint16_t sx = (uint16_t)(((uint32_t)x * bmp_w) / W);
      if (sx >= bmp_w) sx = (uint16_t)(bmp_w - 1u);
      out_rgb[x * 3 + 0] = src[sx * 3 + 2]; // R
      out_rgb[x * 3 + 1] = src[sx * 3 + 1]; // G
      out_rgb[x * 3 + 2] = src[sx * 3 + 0]; // B
    }
  } else {
    // Встроенная заставка 320x256 -> масштабируем на W x H (160x120 / 320x256 / 640x496)
    uint16_t sy = (uint16_t)(((uint32_t)y * 256u) / H);
    if (sy >= 256u) sy = 255u;
    uint8_t builtin_id = (s_pic_id >= 1u && s_pic_id <= SSTV_BUILTIN_COUNT) ? s_pic_id : 1u;
    sstv_builtin_render_row(builtin_id, sy, out_rgb);
    if (W > 320u) {
      // Растягиваем справа налево, чтобы не затирать ещё не прочитанные пиксели (320 -> 512/640/800)
      for (int16_t x = (int16_t)(W - 1u); x >= 0; x--) {
        uint16_t sx = (uint16_t)(((uint32_t)x * 320u) / W);
        out_rgb[x * 3 + 0] = out_rgb[sx * 3 + 0];
        out_rgb[x * 3 + 1] = out_rgb[sx * 3 + 1];
        out_rgb[x * 3 + 2] = out_rgb[sx * 3 + 2];
      }
    } else if (W < 320u) {
      for (uint16_t x = 0; x < W; x++) {
        uint16_t sx = (uint16_t)(((uint32_t)x * 320u) / W);
        out_rgb[x * 3 + 0] = out_rgb[sx * 3 + 0];
        out_rgb[x * 3 + 1] = out_rgb[sx * 3 + 1];
        out_rgb[x * 3 + 2] = out_rgb[sx * 3 + 2];
      }
    }
  }

  // Наложение живой телеметрии внизу кадра (масштабируется под W и H)
  uint16_t bar_h = (H >= 480u) ? 36u : (H <= 140u) ? 12u : 20u;
  if (s_overlay[0] && y >= (uint16_t)(H - bar_h)) {
    for (uint16_t i = 0; i < W * 3u; i++) out_rgb[i] = (uint8_t)(out_rgb[i] / 3u);
    uint8_t scale = (W >= 640u) ? 4u : (W <= 160u) ? 1u : 2u;
    uint16_t local_y = (uint16_t)(y - (H - bar_h));
    uint16_t pad_y = (uint16_t)((bar_h - 7u * scale) / 2u);
    if (local_y >= pad_y && local_y < (uint16_t)(pad_y + 7u * scale)) {
      uint8_t font_row = (uint8_t)((local_y - pad_y) / scale);
      size_t slen = strlen(s_overlay);
      if (slen > 26u) slen = 26u;
      uint16_t char_step = (uint16_t)(6u * scale);
      uint16_t start_x = (uint16_t)((W - slen * char_step) / 2u);
      for (size_t ci = 0; ci < slen; ci++) {
        uint8_t ch = (uint8_t)s_overlay[ci];
        const uint8_t* glyph;
        if (ch >= 0x80u && ch < (uint8_t)(0x80u + 66u)) {
          glyph = FONT5x7_RU[ch - 0x80u];
        } else if (ch >= 0x20u && ch <= 0x7Eu) {
          glyph = FONT5x7[ch - 0x20u];
        } else {
          glyph = FONT5x7['?' - 0x20u];
        }
        for (uint8_t col = 0; col < 5u; col++) {
          if ((glyph[col] >> font_row) & 1u) {
            uint16_t px = (uint16_t)(start_x + ci * char_step + col * scale);
            for (uint8_t dx = 0; dx < scale && (px + dx) < W; dx++) {
              uint16_t idx = (uint16_t)((px + dx) * 3u);
              out_rgb[idx + 0] = 255;
              out_rgb[idx + 1] = 245;
              out_rgb[idx + 2] = 40;
            }
          }
        }
      }
    }
  }
}

bool sstv_load_message(const char* msg) {
  s_overlay[0] = 0;
  s_pic_id = 0;
  if (!msg) return true;
  while (*msg == ' ') msg++;
  if (msg[0] == '#' && msg[1] >= '0' && msg[1] <= '3') {
    s_pic_id = (uint8_t)(msg[1] - '0');
    msg += 2;
    while (*msg == ' ') msg++;
  }
  if (*msg && strcasecmp(msg, "RAW") != 0 && strcasecmp(msg, "NONE") != 0) {
    // Декодируем UTF-8 кириллицу в индексы шрифта FONT5x7_RU (0x80 + idx)
    size_t out = 0;
    const uint8_t* p = (const uint8_t*)msg;
    while (*p && out + 1 < sizeof(s_overlay)) {
      uint8_t b = *p++;
      if (b < 0x80u) {
        s_overlay[out++] = (char)b;
      } else if ((b == 0xD0u || b == 0xD1u) && *p) {
        uint8_t b2 = *p++;
        if (b == 0xD0u && b2 >= 0x90u && b2 <= 0xBFu)      s_overlay[out++] = (char)(0x80u + (b2 - 0x90u));
        else if (b == 0xD1u && b2 >= 0x80u && b2 <= 0x8Fu) s_overlay[out++] = (char)(0x80u + 16u + (b2 - 0x80u));
        else if (b == 0xD0u && b2 == 0x81u)                s_overlay[out++] = (char)(0x80u + 64u);
        else if (b == 0xD1u && b2 == 0x91u)                s_overlay[out++] = (char)(0x80u + 65u);
        else s_overlay[out++] = '?';
      } else if ((b & 0xC0u) != 0x80u) {
        s_overlay[out++] = '?';
      }
    }
    s_overlay[out] = 0;
  }
  return true;
}


static uint16_t sstv_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {
  (void)tones; (void)buf_size;
  return sstv_load_message(msg) ? kSpecs[s_sub].height : 0;
}

static void sstv_start(uint64_t t0_us) {
  s_t0         = t0_us;
  s_elapsed_us = 0;
  s_phase      = 0;
  s_vis_step   = 0;
  s_row        = 0;
  s_substep    = 0;
  s_pix        = 0;
  s_last_tone  = -1;
  s_finished   = false;
  if (vfo_active_backend() == VFO_BACKEND_SI5351) si5351_set_fast_i2c(true);
  if (s_overlay[0]) {
    for (const char* p = s_overlay; *p; p++) disp_putc(*p);
  }
  gui_status_set_char(0, 0, kSpecs[s_sub].height);
}

static bool sstv_service(void) {
  if (s_finished) return true;
  uint64_t now = time_us_64();
  if (now < s_t0 + s_elapsed_us) return true;

  if (!vfo_is_keyed()) {
    if (!vfo_key(true)) { diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR); return false; }
  }

  const SstvSpec& sp = kSpecs[s_sub];

  // Фаза 0: заголовок калибровки + 10-битный VIS-код (13 шагов)
  if (s_phase == 0) {
    uint8_t vis = sp.vis;
    uint8_t par = (uint8_t)(__builtin_parity((unsigned)(vis & 0x7Fu)) & 1u);
    uint8_t vis8 = (vis & 0x80u) ? vis : (uint8_t)((vis & 0x7Fu) | (par << 7));

    if (s_vis_step == 0)      { set_tone_fast(TONE_BLACK + 64);  s_elapsed_us += 300000ULL; }
    else if (s_vis_step == 1) { set_tone_fast(TONE_SYNC);        s_elapsed_us += 10000ULL;  }
    else if (s_vis_step == 2) { set_tone_fast(TONE_BLACK + 64);  s_elapsed_us += 300000ULL; }
    else if (s_vis_step == 3) { set_tone_fast(TONE_SYNC);        s_elapsed_us += 30000ULL;  }
    else if (s_vis_step >= 4 && s_vis_step <= 11) {
      uint8_t bit = (vis8 >> (s_vis_step - 4u)) & 1u;
      set_tone_fast(bit ? TONE_SYNC : TONE_VIS0);
      s_elapsed_us += 30000ULL;
    } else {
      set_tone_fast(TONE_SYNC);
      s_elapsed_us += 30000ULL;
      s_phase   = 1;
      s_row     = 0;
      s_substep = 0;
      s_pix     = 0;
      if (sstv_is_pd(s_sub)) {
        sstv_prepare_pd_chroma(0);
      } else {
        sstv_render_row(0, s_line_rgb);
      }
      return true;
    }
    s_vis_step++;
    led_tx(true);
    return true;
  }

  // Фаза 1: передача строк изображения (вся строка идёт без прерывания на USB CDC)
  if (s_phase == 1) {
    const uint16_t W = sp.width;
    while (!s_finished) {
      if (s_row >= sp.height) {
        s_finished = true;
        if (vfo_active_backend() == VFO_BACKEND_SI5351) si5351_set_fast_i2c(false);
        vfo_key(false);
        led_tx(false);
        if (Serial) Serial.println(F("[SSTV] TX complete"));
        return true;
      }

      while (time_us_64() < s_t0 + s_elapsed_us) {
        tight_loop_contents();
      }

      // Режимы Robot 8 B/W и Robot 12 B/W (эталон QSSTV modeBW: BP -> Y -> FP -> Sync)
      if (s_sub == SSTV_BW8 || s_sub == SSTV_BW12) {
        if (s_substep == 0) {
          set_tone_fast(TONE_BLACK); // Back Porch 1500 Гц
          s_elapsed_us += sp.porch_us;
          s_substep = 1;
          s_pix = 0;
        } else if (s_substep == 1) {
          uint8_t r = s_line_rgb[s_pix * 3 + 0];
          uint8_t g = s_line_rgb[s_pix * 3 + 1];
          uint8_t b = s_line_rgb[s_pix * 3 + 2];
          uint8_t yv = (uint8_t)(16 + ((66 * r + 129 * g + 25 * b + 128) >> 8));
          set_tone_fast(val_to_tone(yv));
          s_elapsed_us += sp.chan_us / W;
          if (++s_pix >= W) { s_pix = 0; s_substep = 2; }
        } else if (s_substep == 2) {
          set_tone_fast(TONE_BLACK); // Front Porch 1500 Гц
          s_elapsed_us += sp.sep_us;
          s_substep = 3;
        } else {
          set_tone_fast(TONE_SYNC);  // Sync 1200 Гц (6 мс)
          s_elapsed_us += sp.sync_us;
          s_row++;
          s_substep = 0;
          wd_report(WD_CH_MAIN_LOOP);
          if (s_row < sp.height) {
            sstv_render_row(s_row, s_line_rgb);
            if ((s_row & 7u) == 0) gui_status_set_char(0, s_row, sp.height);
          }
          return true;
        }
        continue;
      }

      // Все 7 режимов PD: PD 50 / 90 / 120 / 160 / 180 / 240 / 290 (Sync -> Porch -> Y0 -> Cr -> Cb -> Y1)
      if (sstv_is_pd(s_sub)) {
        if (s_substep == 0)      { set_tone_fast(TONE_SYNC);  s_elapsed_us += sp.sync_us;  s_substep = 1; }
        else if (s_substep == 1) { set_tone_fast(TONE_BLACK); s_elapsed_us += sp.porch_us; s_substep = 2; s_pix = 0; }
        else if (s_substep == 2 || s_substep == 5) {
          uint8_t r = s_line_rgb[s_pix * 3 + 0];
          uint8_t g = s_line_rgb[s_pix * 3 + 1];
          uint8_t b = s_line_rgb[s_pix * 3 + 2];
          uint8_t yv = (uint8_t)(16 + ((66 * r + 129 * g + 25 * b + 128) >> 8));
          set_tone_fast(val_to_tone(yv));
          s_elapsed_us += sp.chan_us / W;
          if (++s_pix >= W) {
            s_pix = 0;
            if (s_substep == 2) {
              s_substep = 3;
            } else {
              s_row += 2u;
              s_substep = 0;
              wd_report(WD_CH_MAIN_LOOP);
              if (s_row < sp.height) {
                sstv_prepare_pd_chroma(s_row);
                if ((s_row & 7u) == 0) gui_status_set_char(0, s_row, sp.height);
              }
              return true;
            }
          }
        } else {
          uint8_t cv = (s_substep == 3) ? s_pd_cr[s_pix] : s_pd_cb[s_pix];
          set_tone_fast(val_to_tone(cv));
          s_elapsed_us += sp.chan_us / W;
          if (++s_pix >= W) {
            s_pix = 0;
            if (s_substep == 3) {
              s_substep = 4;
            } else {
              // Перед передачей Y1 (s_substep == 5) загружаем нечётную строку s_row + 1 в s_line_rgb
              uint16_t y1 = ((uint16_t)(s_row + 1u) < sp.height) ? (uint16_t)(s_row + 1u) : s_row;
              sstv_render_row(y1, s_line_rgb);
              s_substep = 5;
            }
          }
        }
        continue;
      }


      // Режим Wraase SC2-180 (Sync -> Porch -> R -> G -> B без разделителей)
      if (s_sub == SSTV_SC180) {
        if (s_substep == 0)      { set_tone_fast(TONE_SYNC);  s_elapsed_us += sp.sync_us;  s_substep = 1; }
        else if (s_substep == 1) { set_tone_fast(TONE_BLACK); s_elapsed_us += sp.porch_us; s_substep = 2; s_pix = 0; }
        else {
          uint8_t ch = (uint8_t)(s_substep - 2u); // 0=R, 1=G, 2=B
          set_tone_fast(val_to_tone(s_line_rgb[s_pix * 3 + ch]));
          s_elapsed_us += sp.chan_us / W;
          if (++s_pix >= W) {
            s_pix = 0;
            if (s_substep < 4) { s_substep++; }
            else {
              s_row++;
              s_substep = 0;
              wd_report(WD_CH_MAIN_LOOP);
              if (s_row < sp.height) {
                sstv_render_row(s_row, s_line_rgb);
                if ((s_row & 7u) == 0) gui_status_set_char(0, s_row, sp.height);
              }
              return true;
            }
          }
        }
        continue;
      }

      // Режимы Martin M1/M2 (G -> B -> R) и Pasokon P3 HD (R -> G -> B)
      if (s_sub == SSTV_M1 || s_sub == SSTV_M2 || s_sub == SSTV_P3) {
        if (s_substep == 0)      { set_tone_fast(TONE_SYNC);  s_elapsed_us += sp.sync_us;  s_substep = 1; }
        else if (s_substep == 1) { set_tone_fast(TONE_BLACK); s_elapsed_us += sp.porch_us; s_substep = 2; s_pix = 0; }
        else if (s_substep == 2 || s_substep == 4 || s_substep == 6) {
          uint8_t ch = (s_sub == SSTV_P3)
                     ? ((s_substep == 2) ? 0u : (s_substep == 4) ? 1u : 2u)
                     : ((s_substep == 2) ? 1u : (s_substep == 4) ? 2u : 0u);
          set_tone_fast(val_to_tone(s_line_rgb[s_pix * 3 + ch]));
          s_elapsed_us += sp.chan_us / W;
          if (++s_pix >= W) { s_pix = 0; s_substep++; }
        } else {
          set_tone_fast(TONE_BLACK);
          s_elapsed_us += sp.sep_us;
          if (s_substep < 7) s_substep++;
          else {
            s_row++;
            s_substep = 0;
            wd_report(WD_CH_MAIN_LOOP);
            if (s_row < sp.height) {
              sstv_render_row(s_row, s_line_rgb);
              if ((s_row & 7u) == 0) gui_status_set_char(0, s_row, sp.height);
            }
            return true;
          }
        }
        continue;
      }

      // Режимы Scottie S1/S2/DX (Sep -> G -> Sep -> B -> Sync -> Porch -> R)
      if (s_sub == SSTV_S1 || s_sub == SSTV_S2 || s_sub == SSTV_SDX) {
        if (s_substep == 0)      { set_tone_fast(TONE_BLACK); s_elapsed_us += sp.sep_us;   s_substep = 1; s_pix = 0; }
        else if (s_substep == 1) {
          set_tone_fast(val_to_tone(s_line_rgb[s_pix * 3 + 1]));
          s_elapsed_us += sp.chan_us / 320u;
          if (++s_pix >= 320u) { s_pix = 0; s_substep = 2; }
        } else if (s_substep == 2) { set_tone_fast(TONE_BLACK); s_elapsed_us += sp.sep_us;   s_substep = 3; s_pix = 0; }
        else if (s_substep == 3) {
          set_tone_fast(val_to_tone(s_line_rgb[s_pix * 3 + 2]));
          s_elapsed_us += sp.chan_us / 320u;
          if (++s_pix >= 320u) { s_pix = 0; s_substep = 4; }
        } else if (s_substep == 4) { set_tone_fast(TONE_SYNC);  s_elapsed_us += sp.sync_us;  s_substep = 5; }
        else if (s_substep == 5) { set_tone_fast(TONE_BLACK); s_elapsed_us += sp.porch_us; s_substep = 6; s_pix = 0; }
        else {
          set_tone_fast(val_to_tone(s_line_rgb[s_pix * 3 + 0]));
          s_elapsed_us += sp.chan_us / 320u;
          if (++s_pix >= 320u) {
            s_pix = 0;
            s_row++;
            s_substep = 0;
            wd_report(WD_CH_MAIN_LOOP);
            if (s_row < sp.height) {
              sstv_render_row(s_row, s_line_rgb);
              if ((s_row & 7u) == 0) gui_status_set_char(0, s_row, sp.height);
            }
            return true;
          }
        }
        continue;
      }

      // Режимы Robot 36 и Robot 72 (Sync -> Porch -> Y -> Sep -> Chroma)
      if (s_substep == 0)      { set_tone_fast(TONE_SYNC);  s_elapsed_us += sp.sync_us;  s_substep = 1; }
      else if (s_substep == 1) { set_tone_fast(TONE_BLACK); s_elapsed_us += sp.porch_us; s_substep = 2; s_pix = 0; }
      else if (s_substep == 2) {
        uint8_t r = s_line_rgb[s_pix * 3 + 0];
        uint8_t g = s_line_rgb[s_pix * 3 + 1];
        uint8_t b = s_line_rgb[s_pix * 3 + 2];
        uint8_t yv = (uint8_t)(16 + ((66 * r + 129 * g + 25 * b + 128) >> 8));
        set_tone_fast(val_to_tone(yv));
        s_elapsed_us += sp.chan_us / 320u;
        if (++s_pix >= 320u) { s_pix = 0; s_substep = 3; }
      } else if (s_substep == 3) {
        bool even = ((s_row & 1u) == 0);
        set_tone_fast((s_sub == SSTV_R72 || even) ? TONE_BLACK : TONE_WHITE);
        s_elapsed_us += sp.sep_us;
        s_substep = 4;
      } else if (s_substep == 4) {
        set_tone_fast(TONE_BLACK + 64);
        s_elapsed_us += 1500ULL;
        s_substep = 5;
        s_pix = 0;
      } else if (s_sub == SSTV_R72 && s_substep == 6) {
        set_tone_fast(TONE_WHITE);
        s_elapsed_us += sp.sep_us;
        s_substep = 7;
      } else if (s_sub == SSTV_R72 && s_substep == 7) {
        set_tone_fast(TONE_BLACK + 64);
        s_elapsed_us += 1500ULL;
        s_substep = 8;
        s_pix = 0;
      } else {
        uint8_t r = s_line_rgb[s_pix * 3 + 0];
        uint8_t g = s_line_rgb[s_pix * 3 + 1];
        uint8_t b = s_line_rgb[s_pix * 3 + 2];
        bool send_cr = (s_sub == SSTV_R72) ? (s_substep == 5) : ((s_row & 1u) == 0);
        int cv = send_cr ? (128 + ((112 * r - 94 * g - 18 * b + 128) >> 8))
                         : (128 + ((-38 * r - 74 * g + 112 * b + 128) >> 8));
        if (cv < 0) cv = 0;
        if (cv > 255) cv = 255;
        set_tone_fast(val_to_tone((uint8_t)cv));
        s_elapsed_us += sp.chroma_us / 320u;
        if (++s_pix >= 320u) {
          s_pix = 0;
          if (s_sub == SSTV_R72 && s_substep == 5) {
            s_substep = 6;
          } else {
            s_row++;
            s_substep = 0;
            wd_report(WD_CH_MAIN_LOOP);
            if (s_row < sp.height) {
              sstv_render_row(s_row, s_line_rgb);
              if ((s_row & 7u) == 0) gui_status_set_char(0, s_row, sp.height);
            }
            return true;
          }
        }
      }
    }
  }
  return true;
}

static void sstv_abort(void) {
  s_finished = true;
  if (vfo_active_backend() == VFO_BACKEND_SI5351) si5351_set_fast_i2c(false);
  vfo_key(false);
  led_tx(false);
}

static bool sstv_is_finished(void) { return s_finished; }

static const Mode s_sstv = {
  .desc = sstv_desc, .encode = sstv_encode, .start = sstv_start,
  .service = sstv_service, .abort = sstv_abort, .is_finished = sstv_is_finished,
};

const Mode* mode_sstv(void) { return &s_sstv; }

