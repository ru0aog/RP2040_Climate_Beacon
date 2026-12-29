// ============================================================================
// src/ui/gui_cmd.cpp — реализация машинных команд панели и обмена файлами/SSTV
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "gui_cmd.h"  
#include "gui_status.h"  
#include "../beacon_state.h"  
#include "../trx/tx_seq.h"  
#include "../modes/mode_iface.h"
#include "../vfo/vfo.h"
#include "../storage/file_manager.h"  
#include "../storage/flash_store.h"  
#include "../storage/config_parser.h"
#include "../board_init.h"
#include "../disp/oled.h"
#include "../gps/gps.h"
#include "../watchdog.h"
#include "../bt/bt_uart.h"
#include <Adafruit_TinyUSB.h>
#include "pico/stdlib.h"  
#include <stdio.h>  
#include <string.h>  
#include <stdlib.h>  
#include <ctype.h>  
  
// Глобалы ручной передачи — объявлены в serial_cmd.cpp / config.h,  
// используются st_tx_prepare для выбора моды и текста.  
extern char     g_tx_text[1024];  // размер = определению в главном файле  
extern uint32_t g_tx_freq_override;  
extern uint8_t  g_tx_mode_override;  
extern uint8_t  g_cw_wpm;    
extern uint8_t  g_tx_wpm_override;   // WPM из CWTX/GTX — одноразовый, сброс в st_tx_stop  
extern uint32_t g_tx_submode;        // подрежим из GTX — одноразовый, сброс в st_tx_stop
extern bool     g_rtty_invert;    
extern uint16_t g_rtty_baud_x100;   // RTTY: бод x100 (RTTYTX/GTX)    
extern int16_t  g_rtty_shift_hz;    // RTTY: разнос, <0 = INV    
extern uint16_t g_rsid_code;
extern BeaconRuntime rt;   // rt.state — если не виден через beacon_state.h  
  
char g_txt_work_buf[4096];

// --- STMON ------------------------------------------------------------------  
void gui_cmd_stmon(char* arg) {  
    if (arg && *arg)  
        gui_status_set_mon(atoi(arg) != 0);  
    g_cmd_io->printf("STMON=%d\r\n", gui_status_mon() ? 1 : 0);  
}  

// Обновить произвольный тег [TAG]=val_str в буфере SET.TXT и запланировать запись во Flash
static void save_tag_to_set(const char* tag_with_eq, const char* val_str) {
    const uint8_t* src = fm_file_data(FM_SET);
    uint32_t len = fm_file_size(FM_SET);
    if (!src || len == 0) return;

    char* const buf = g_txt_work_buf;
    const size_t buf_sz = sizeof(g_txt_work_buf);
    if (len >= buf_sz - 48) len = buf_sz - 48;
    memcpy(buf, src, len);
    buf[len] = 0;

    const size_t tlen = strlen(tag_with_eq);
    const size_t vlen = strlen(val_str);
    char* pos = NULL;
    for (uint32_t i = 0; i + tlen <= len; i++) {
        if ((i == 0 || buf[i - 1] == '\n' || buf[i - 1] == '\r') &&
            memcmp(buf + i, tag_with_eq, tlen) == 0) {
            pos = buf + i;
            break;
        }
    }

    if (pos) {
        char* val = pos + tlen;
        while (*val == ' ' || *val == '\t') val++;
        char* eol = val;
        while (*eol && *eol != '\r' && *eol != '\n') eol++;
        size_t tail_len = strlen(eol);
        if ((size_t)(val - buf) + vlen + tail_len < buf_sz) {
            memmove(val + vlen, eol, tail_len + 1);
            memcpy(val, val_str, vlen);
            len = (uint32_t)((val - buf) + vlen + tail_len);
        }
    } else {
        if (len > 0 && buf[len - 1] != '\n') {
            buf[len++] = '\r';
            buf[len++] = '\n';
        }
        int n = snprintf(buf + len, buf_sz - len, "%s%s\r\n", tag_with_eq, val_str);
        if (n > 0) len += (uint32_t)n;
    }

    fm_file_write(FM_SET, (const uint8_t*)buf, len);
    flash_store_request(FREQ_CONFIG);
}

// --- GREV -------------------------------------------------------------------  
void gui_cmd_grev(char* arg) {  
    if (arg && *arg) {  
        if (rt.state != ST_IDLE) {  
            g_cmd_io->printf("ERR GREV: busy (state=%d) — send TXSTOP first\r\n", rt.state);  
            return;  
        }  
        bool rev = (atoi(arg) != 0);
        if (rev != vfo_get_reverse()) {
            vfo_set_reverse(rev);  
            hw_cfg.vfo_reverse = rev;
            save_tag_to_set("[REVERSE]=", rev ? "1" : "0");
        }
    }  
    g_cmd_io->printf("GREV=%d\r\n", vfo_get_reverse() ? 1 : 0);  
}  

// --- GFREQ ------------------------------------------------------------------  
void gui_cmd_gfreq(char* arg) {  
    if (arg && *arg) {  
        unsigned long f = strtoul(arg, NULL, 10);  
        if (f < 8000UL || f > 256000000UL) {  
            g_cmd_io->printf("ERR GFREQ: freq '%s'\r\n", arg);  
            return;  
        }  
        if (rt.state != ST_IDLE) {  
            g_cmd_io->printf("ERR GFREQ: busy (state=%d) — send TXSTOP first\r\n", rt.state);  
            return;  
        }  
        if ((uint32_t)f != hw_cfg.panel_freq_hz) {  
            hw_cfg.panel_freq_hz = (uint32_t)f;  
            char fbuf[16];  
            snprintf(fbuf, sizeof(fbuf), "%lu", f);  
            save_tag_to_set("[FREQ_PANEL]=", fbuf);  
        }  
    }  
    g_cmd_io->printf("GFREQ=%lu\r\n", (unsigned long)hw_cfg.panel_freq_hz);  
}  

// --- GAPRS ------------------------------------------------------------------
// GAPRS [freq_hz] [baud] — чтение или быстрая смена частоты/скорости KISS TNC в ОЗУ (без износа Flash)
void gui_cmd_gaprs(char* arg) {
    if (arg) {
        while (*arg == ' ') arg++;
        if (*arg) {
            if (rt.state != ST_IDLE) {
                g_cmd_io->printf("ERR GAPRS: busy (state=%d) — send TXSTOP first\r\n", rt.state);
                return;
            }
            unsigned long f = 0;
            unsigned b = 0;
            int n = sscanf(arg, "%lu %u", &f, &b);
            if (n < 1 || f < 8000UL || f > 256000000UL) {
                g_cmd_io->printf("ERR GAPRS: freq '%s'\r\n", arg);
                return;
            }
            if (n >= 2 && b != 300u && b != 600u && b != 1200u && b != 2400u) {
                g_cmd_io->printf("ERR GAPRS: baud %u (allowed 300/600/1200/2400)\r\n", b);
                return;
            }
            hw_cfg.aprs_freq_hz = (uint32_t)f;
            if (n >= 2) hw_cfg.aprs_baud = (uint16_t)b;
        }
    }
    g_cmd_io->printf("GAPRS=%lu %u\r\n",
                     (unsigned long)hw_cfg.aprs_freq_hz,
                     (unsigned)hw_cfg.aprs_baud);
}


// --- GTX --------------------------------------------------------------------  
// GTX <мода> <freq_hz> [парам] <текст>  
//   CW    — парам = WPM (5..40, опционально)  
//   RTTY  — парам = INV (0/1, опционально)  
//   RSID  — парам = код 0..255 (обязательно)  
//   HELL/WHELL/JTTY/AX25 — без парама  
// Прямая команда имеет приоритет: при занятом автомате панель шлёт  
// TXSTOP -> ждёт state=IDLE -> повторяет GTX.  
void gui_cmd_gtx(char* arg) {  
    if (!arg) { g_cmd_io->printf("ERR GTX: args\n"); return; }  
    while (*arg == ' ') arg++;  
  
    // мода  
    char* mode_s = arg;  
    while (*arg && *arg != ' ') arg++;  
    if (!*arg) { g_cmd_io->printf("ERR GTX: usage GTX <mode> <freq> [param] <text>\n"); return; }  
    *arg++ = 0;  
    for (char* p = mode_s; *p; p++) *p = toupper((unsigned char)*p);  
    while (*arg == ' ') arg++;  
  
    // частота  
    char* freq_s = arg;  
    while (*arg && *arg != ' ') arg++;  
    if (*arg) *arg++ = 0;  
    while (*arg == ' ') arg++;  
    unsigned long f = strtoul(freq_s, NULL, 10);  
    if (f < 8000UL || f > 256000000UL) {  
        g_cmd_io->printf("ERR GTX: freq '%s'\n", freq_s);  
        return;  
    }  
  
    // опциональный числовой парам перед текстом (или в конце строки для RSID)  
    long param = -1;   // -1 = не задан  
    if (*arg) {
        char* sp = strchr(arg, ' ');  
        if (sp) *sp = 0;  
        char* end = NULL;  
        long v = strtol(arg, &end, 10);  
        if (end && *end == 0 && *arg) {  
            param = v;  
            arg = sp ? (sp + 1) : end;  
        } else if (sp) {  
            *sp = ' ';   // не число — это начало текста  
        }  
        while (*arg == ' ') arg++;  
    }
    // текст обязателен для всех мод, кроме RSID, WSPR, FT8/FT4 и SSTV (без наложения)
    if (!*arg && strcmp(mode_s, "RSID") && strcmp(mode_s, "WSPR") &&
        strcmp(mode_s, "FT8") && strcmp(mode_s, "FT4") && strcmp(mode_s, "SSTV")) {   
        g_cmd_io->printf("ERR GTX: empty text\n"); return;   
    }

  
    if (rt.state != ST_IDLE) {  
        g_cmd_io->printf("ERR GTX: busy (state=%d) — send TXSTOP first\n", rt.state);  
        return;  
    }  
  
    // маппинг моды  
    uint8_t mode = 0xFF;  
    if      (!strcmp(mode_s, "CW"))    mode = MODE_CW;  
    else if (!strcmp(mode_s, "RTTY"))  mode = MODE_RTTY;  
    else if (!strcmp(mode_s, "JTTY"))  mode = MODE_JTTY;  
    else if (!strcmp(mode_s, "HELL"))  mode = MODE_HELL;  
    else if (!strcmp(mode_s, "WHELL")) mode = MODE_WHELL;  
    else if (!strcmp(mode_s, "RSID"))  mode = MODE_RSID;  
    else if (!strcmp(mode_s, "AX25"))  mode = MODE_AX25;  
    else if (!strcmp(mode_s, "OLIVIA"))   mode = MODE_OLIVIA;
    else if (!strcmp(mode_s, "CONTESTIA"))mode = MODE_CONTESTIA;
    else if (!strcmp(mode_s, "MFSK") || !strcmp(mode_s, "MFSK16")) mode = MODE_MFSK16;
    else if (!strcmp(mode_s, "THOR"))     mode = MODE_THOR;
    else if (!strcmp(mode_s, "DOMINOEX")) mode = MODE_DOMINOEX;
    else if (!strcmp(mode_s, "FSQ"))      mode = MODE_FSQ;
    else if (!strcmp(mode_s, "IFKP"))     mode = MODE_IFKP;
    else if (!strcmp(mode_s, "NAVTEX"))   mode = MODE_NAVTEX;
    else if (!strcmp(mode_s, "WSPR"))     mode = MODE_WSPR;
    else if (!strcmp(mode_s, "QRSS"))     mode = MODE_QRSS;
    else if (!strcmp(mode_s, "DFCW"))   { mode = MODE_QRSS; if (param < 0) param = 103; }
    else if (!strcmp(mode_s, "FSKCW"))  { mode = MODE_QRSS; if (param < 0) param = 203; }
    else if (!strcmp(mode_s, "FT8"))      mode = MODE_FT8;
    else if (!strcmp(mode_s, "FT4"))    { mode = MODE_FT8;  param = 4; }
    else if (!strcmp(mode_s, "JS8"))    { mode = MODE_FT8;  param = 10; }
    else if (!strcmp(mode_s, "PSK31"))    mode = MODE_PSK31;
    else if (!strcmp(mode_s, "SSTV"))     mode = MODE_SSTV;
    else { g_cmd_io->printf("ERR GTX: unknown mode '%s'\n", mode_s); return; }  

  
    // параметры по моде  
    switch (mode) {  
    case MODE_CW:    
        if (param >= 0) {    
            if (param < 5 || param > 40) { g_cmd_io->printf("ERR GTX: wpm 5..40\n"); return; }    
            g_tx_wpm_override = (uint8_t)param;   // одноразовый — расписание не наследует    
        }    
        break;    
    case MODE_RTTY:    
        // param = baud_x100 (опционально); разнос/INV — через g_rtty_shift_hz,    
        // который ставит RTTYTX. Без парама — текущие g_rtty_* не трогаем.    
        if (param >= 0) {    
            if (param < 1000 || param > 30000) {    
                g_cmd_io->printf("ERR GTX: rtty baud_x100 1000..30000\n"); return;    
            }    
            g_rtty_baud_x100 = (uint16_t)param;    
        }    
        break;    
    case MODE_RSID:  
        if (param < 0 || param > 0x0FFF) { g_cmd_io->printf("ERR GTX: rsid code 0..4095\n"); return; }  
        g_rsid_code = (uint16_t)param;  
        break;  
    case MODE_FSQ:
    case MODE_IFKP:
    case MODE_THOR:
    case MODE_DOMINOEX:
    case MODE_OLIVIA:
    case MODE_CONTESTIA:
    case MODE_MFSK16:
    case MODE_AX25:
    case MODE_QRSS:
    case MODE_FT8:
    case MODE_PSK31:
    case MODE_WHELL:
        g_tx_submode = (param > 0) ? (uint32_t)param : 0;
        break;
    case MODE_SSTV:
        g_tx_submode = (param > 0) ? (uint32_t)param : 36;
        break;
    case MODE_WSPR:
        g_tx_submode = (param >= 0) ? (uint32_t)param : 20;
        break;
    default:  
        break;   // HELL/JTTY — без параметров  
    }  
  
    strncpy(g_tx_text, arg, sizeof(g_tx_text) - 1);  
    g_tx_text[sizeof(g_tx_text) - 1] = 0;  
    g_tx_freq_override = (uint32_t)f;  
    g_tx_mode_override = mode;  
  
    // Авто-подбор кода RSID для макроса {RSID} внутри текста по моде и подрежиму
    uint16_t auto_rsid = 0;
    switch (mode) {
        case MODE_CW:   auto_rsid = 26; break;
        case MODE_RTTY: auto_rsid = (g_rtty_baud_x100 == 5000) ? 40 : (g_rtty_baud_x100 == 7500) ? 41 : 39; break;
        case MODE_HELL: auto_rsid = 104; break;
        case MODE_MFSK16:
            auto_rsid = (g_tx_submode == 4)  ? 0   : (g_tx_submode == 8)   ? 60  :
                        (g_tx_submode == 11) ? 148 : (g_tx_submode == 22)  ? 152 :
                        (g_tx_submode == 31) ? 687 : (g_tx_submode == 32)  ? 147 :
                        (g_tx_submode == 64) ? 620 : (g_tx_submode == 128) ? 625 : 57; // MFSK-16
            break;
        case MODE_IFKP: auto_rsid = 1171; break;
        case MODE_THOR:
            auto_rsid = (g_tx_submode == 4) ? 136 : (g_tx_submode == 5) ? 139 :
                        (g_tx_submode == 8) ? 137 : (g_tx_submode == 16) ? 138 :
                        (g_tx_submode == 22) ? 145 : 143; // 11 по умолч.
            break;
        case MODE_DOMINOEX:
            auto_rsid = (g_tx_submode == 4) ? 84 : (g_tx_submode == 5) ? 85 :
                        (g_tx_submode == 11) ? 87 : (g_tx_submode == 16) ? 88 :
                        (g_tx_submode == 22) ? 90 : 86; // 8 по умолч.
            break;
        case MODE_OLIVIA:
            auto_rsid = (g_tx_submode == 40125) ? 203 : (g_tx_submode == 40250) ? 75 :
                        (g_tx_submode == 80500) ? 72 : (g_tx_submode == 160500) ? 70 :
                        (g_tx_submode == 161000) ? 73 : (g_tx_submode == 321000) ? 71 : 69; // 8/250
            break;
        case MODE_CONTESTIA:
            auto_rsid = (g_tx_submode == 40125) ? 204 : (g_tx_submode == 40250) ? 55 :
                        (g_tx_submode == 80500) ? 52 : (g_tx_submode == 160500) ? 50 :
                        (g_tx_submode == 161000) ? 53 : (g_tx_submode == 321000) ? 51 : 49; // 8/250
            break;
        default: break;
    }

    // контекст для телеметрии [ST] и секвенсора {RSID}
    tx_seq_set_ctx((uint32_t)f,    
                   g_tx_wpm_override ? g_tx_wpm_override : g_cw_wpm,    
                   auto_rsid, mode, 0, 0, g_tx_submode);    
  
    g_cmd_io->printf("OK GTX: %s f=%lu Hz text='%s'\n", mode_s, f, g_tx_text);  
    beacon_set_state(ST_TX_PREPARE);  
}

static bool cdc_write_chunked(const uint8_t* data, uint32_t len) {
    if (!data && len) return false;
    uint32_t off = 0;
    uint32_t last_progress = millis();
    bool is_usb = (g_cmd_io == &Serial);
    while (off < len) {
        TinyUSBDevice.task();
        wd_report(WD_CH_MAIN_LOOP);
        int avail = is_usb ? Serial.availableForWrite() : 64;
        if (avail > 0) {
            uint32_t n = len - off;
            if (n > 64u) n = 64u;
            if (n > (uint32_t)avail) n = (uint32_t)avail;
            size_t written = g_cmd_io->write(data + off, n);
            if (written > 0) {
                off += (uint32_t)written;
                last_progress = millis();
            }
        }
        if ((uint32_t)(millis() - last_progress) >= 5000u) {
            return false;
        }
        if (off < len) {
            delay(is_usb ? 1 : 3);
        }
    }
    return true;
}

// --- GTXREAD / GTXWRITE -----------------------------------------------------
void gui_cmd_gtxread(void) {
    const uint8_t* data = fm_file_data(FM_TX);
    uint32_t len = fm_file_size(FM_TX);
    g_cmd_io->println(F("<<TX_BEGIN>>"));
    TinyUSBDevice.task();
    if (data && len > 0) {
        if (!cdc_write_chunked(data, len)) return;
        if (data[len - 1] != '\n') g_cmd_io->println();
    }
    g_cmd_io->println(F("<<TX_END>>"));
    TinyUSBDevice.task();
}

bool gui_cmd_gtxwrite_commit(const uint8_t* data, uint32_t len) {
    if (!data || len == 0 || len > 4076u) {
        g_cmd_io->println(F("ERR GTXWRITE: invalid size (1..4076 B)"));
        return false;
    }
    if (rt.state == ST_TX_ACTIVE) {
        rt.last_tx_stop_reason = TX_STOP_CONFIG;
        beacon_set_state(ST_TX_STOP);
    }
    fm_file_write(FM_TX, data, len);
    cfg_parse_tx(fm_file_data(FM_TX), fm_file_size(FM_TX), &tx_cfg);
    flash_store_request(FREQ_CONFIG);
    rt.config_pending = true;
    g_cmd_io->printf("OK GTXWRITE: %lu bytes saved & parsed\r\n", (unsigned long)len);
    return true;
}

// --- GSETREAD / GSETWRITE ---------------------------------------------------
void gui_cmd_gsetread(void) {
    const uint8_t* data = fm_file_data(FM_SET);
    uint32_t len = fm_file_size(FM_SET);
    g_cmd_io->println(F("<<SET_BEGIN>>"));
    TinyUSBDevice.task();
    if (data && len > 0) {
        if (!cdc_write_chunked(data, len)) return;
        if (data[len - 1] != '\n') g_cmd_io->println();
    }
    // Передаём панели список пинов, занятых обнаруженными на плате устройствами
    g_cmd_io->print(F(";SYS_USED="));
    bool first = true;
    const uint8_t* dt = board_devices_table();
    static const char* kDevNames[6] = { "Si5351", "DS3231", "BMP280", "AHT20", "AT24C32", "OLED" };
    if (dt) {
        for (uint8_t i = 0; i < 6; i++) {
            const uint8_t* d = dt + i * 5;
            if (d[0] == 0) continue;
            if (!first) g_cmd_io->print(',');
            g_cmd_io->printf("%u:%s(SDA),%u:%s(SCL)", (unsigned)d[2], kDevNames[i], (unsigned)d[3], kDevNames[i]);
            first = false;
        }
    }
    uint8_t osda = 0, oscl = 0;
    if (oled_get_pins(&osda, &oscl)) {
        if (!first) g_cmd_io->print(',');
        g_cmd_io->printf("%u:OLED(SDA),%u:OLED(SCL)", (unsigned)osda, (unsigned)oscl);
    }
    g_cmd_io->println();
    g_cmd_io->println(F("<<SET_END>>"));
}

bool gui_cmd_gsetwrite_commit(const uint8_t* data, uint32_t len) {
    if (!data || len == 0 || len > 4076u) {
        g_cmd_io->println(F("ERR GSETWRITE: invalid size (1..4076 B)"));
        return false;
    }
    if (rt.state == ST_TX_ACTIVE) {
        rt.last_tx_stop_reason = TX_STOP_CONFIG;
        beacon_set_state(ST_TX_STOP);
    }
    fm_file_write(FM_SET, data, len);
    cfg_parse_set(fm_file_data(FM_SET), fm_file_size(FM_SET), &hw_cfg);
    flash_store_request(FREQ_CONFIG);
    rt.config_pending = true;
    g_cmd_io->printf("OK GSETWRITE: %lu bytes saved & parsed\r\n", (unsigned long)len);
    return true;
}

// --- GGPS -------------------------------------------------------------------
void gui_cmd_ggps(void) {
    g_cmd_io->printf("GGPS=%d coords=\"%s\" loc=%s pps=%lu\r\n",
                  gps_has_fix() ? 1 : 0,
                  gps_coords_str(),
                  gps_locator_str(),
                  (unsigned long)gps_pps_count());
}

// --- GPIC (прямая загрузка/чтение картинок SSTV по USB CDC) -----------------
static int b64_val(char c) {
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '+') return 62;
    if (c == '/') return 63;
    return -1;
}

static uint32_t b64_decode_line(const char* src, uint8_t* dst, uint32_t max_out) {
    uint32_t out = 0;
    int q[4], qn = 0;
    for (const char* p = src; *p; p++) {
        if (*p == '=') { q[qn++] = 0; }
        else {
            int v = b64_val(*p);
            if (v < 0) continue;
            q[qn++] = v;
        }
        if (qn == 4) {
            if (out < max_out) dst[out++] = (uint8_t)((q[0] << 2) | (q[1] >> 4));
            if (out < max_out && *(p - 1) != '=') dst[out++] = (uint8_t)(((q[1] & 0x0F) << 4) | (q[2] >> 2));
            if (out < max_out && *p != '=') dst[out++] = (uint8_t)(((q[2] & 0x03) << 6) | q[3]);
            qn = 0;
        }
    }
    return out;
}

static void b64_encode_block(const uint8_t* src, uint32_t len, char* dst) {
    static const char kB64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    uint32_t j = 0;
    for (uint32_t i = 0; i < len; i += 3) {
        uint32_t v = ((uint32_t)src[i]) << 16;
        if (i + 1 < len) v |= ((uint32_t)src[i + 1]) << 8;
        if (i + 2 < len) v |= ((uint32_t)src[i + 2]);
        dst[j++] = kB64[(v >> 18) & 0x3F];
        dst[j++] = kB64[(v >> 12) & 0x3F];
        dst[j++] = (i + 1 < len) ? kB64[(v >> 6) & 0x3F] : '=';
        dst[j++] = (i + 2 < len) ? kB64[v & 0x3F] : '=';
    }
    dst[j] = 0;
}

void gui_cmd_gpic(char* arg) {
    if (!arg) { g_cmd_io->println(F("ERR GPIC: args")); return; }
    while (*arg == ' ') arg++;
    char op = (char)toupper((unsigned char)*arg++);
    while (*arg == ' ') arg++;

    if (op == 'I') {
        uint8_t cnt = flash_pic_slot_count();
        g_cmd_io->printf("GPIC_INFO slots=%u", (unsigned)cnt);
        for (uint8_t s = 0; s < cnt; s++) {
            uint16_t w = 320, h = 256;
            uint32_t sz = FS_PIC_DEF_BMP_SZ;
            bool ok = flash_pic_get_info(s, &w, &h, &sz);
            g_cmd_io->printf(" #%u:%s:%ux%u:%lu", (unsigned)(s + 1), ok ? "USR" : "DEF",
                          (unsigned)w, (unsigned)h, (unsigned long)sz);
        }
        g_cmd_io->println();
        return;
    }

    int slot_in = 0, sec = 0;
    if (sscanf(arg, "%d %d", &slot_in, &sec) < 2 || slot_in < 0 || slot_in > 3 ||
        sec < 0 || sec >= (int)FS_PIC_SECTORS) {
        g_cmd_io->println(F("ERR GPIC: slot 0..3, sec 0..233"));
        return;
    }
    uint8_t slot = 0; // пользовательский слот PIC_00.BMP для записи

    if (op == 'E') {
        if (rt.state == ST_TX_ACTIVE) {
            rt.last_tx_stop_reason = TX_STOP_CONFIG;
            beacon_set_state(ST_TX_STOP);
        }
        if (sec < 1 || sec > (int)FS_PIC_SECTORS) {
            g_cmd_io->println(F("ERR_ERASE: count"));
            return;
        }
        if (flash_pic_erase_sectors(slot, (uint16_t)sec)) {
            g_cmd_io->printf("OK_ERASE %d\r\n", sec);
        } else {
            g_cmd_io->println(F("ERR_ERASE: flash"));
        }
        return;
    }

    if (op == 'W') {
        if (rt.state == ST_TX_ACTIVE) {
            rt.last_tx_stop_reason = TX_STOP_CONFIG;
            beacon_set_state(ST_TX_STOP);
        }
        uint8_t* buf = (uint8_t*)g_txt_work_buf;
        memset(buf, 0xFF, FS_SECTOR_SIZE);
        g_cmd_io->println(F("READY_SEC"));

        char line[160];
        uint16_t lpos = 0;
        uint32_t got = 0;
        uint32_t t0 = millis();
        bool done = false;

        g_cmd_io->flush();
        while (!done) {
            TinyUSBDevice.task();
            wd_report(WD_CH_MAIN_LOOP);
            while (g_cmd_io->available() > 0) {
                int c = g_cmd_io->read();
                if (c < 0) break;
                char ch = (char)c;
                t0 = millis();
                if (ch == '\r') continue;
                if (ch == '\n') {
                    line[lpos] = 0;
                    lpos = 0;
                    if (strcmp(line, "<<PIC_W_END>>") == 0) {
                        done = true;
                        break;
                    }
                    if (line[0] != 0 && got < FS_SECTOR_SIZE) {
                        got += b64_decode_line(line, buf + got, FS_SECTOR_SIZE - got);
                    }
                } else if (lpos < sizeof(line) - 1) {
                    line[lpos++] = ch;
                }
            }
            if (!done && (uint32_t)(millis() - t0) > 3500u) {
                g_cmd_io->printf("ERR_SEC %d timeout (%lu/4096)\r\n", sec, (unsigned long)got);
                return;
            }
        }

        if (got != FS_SECTOR_SIZE) {
            g_cmd_io->printf("ERR_SEC %d len=%lu\r\n", sec, (unsigned long)got);
            return;
        }
        if (flash_pic_write_sector(slot, (uint16_t)sec, buf)) {
            if (sec == 0) fm_refresh_pic_sizes();
            g_cmd_io->printf("OK_SEC %d\r\n", sec);
        } else {
            g_cmd_io->printf("ERR_SEC %d flash\r\n", sec);
        }
    }

    else if (op == 'R') {
        uint8_t* sec_buf = (uint8_t*)g_txt_work_buf;
        uint32_t sec_off = (uint32_t)sec * FS_SECTOR_SIZE;
        memset(sec_buf, 0, FS_SECTOR_SIZE);

        if (slot_in == 0) {
            uint32_t psz = FS_PIC_DEF_BMP_SZ;
            bool valid = flash_pic_get_info(0, nullptr, nullptr, &psz);
            if (sec_off < psz) {
                uint32_t avail = psz - sec_off;
                if (avail > FS_SECTOR_SIZE) avail = FS_SECTOR_SIZE;
                if (valid) memcpy(sec_buf, flash_pic_xip_ptr(0) + sec_off, avail);
                else fm_pic_read_builtin(0, sec_off, sec_buf, avail);
            }
        } else {
            if (sec_off < FS_PIC_DEF_BMP_SZ) {
                uint32_t avail = FS_PIC_DEF_BMP_SZ - sec_off;
                if (avail > FS_SECTOR_SIZE) avail = FS_SECTOR_SIZE;
                fm_pic_read_builtin((uint8_t)(slot_in - 1), sec_off, sec_buf, avail);
            }
        }

        char b64[132];
        g_cmd_io->printf("<<PIC_SEC %d>>\r\n", sec);
        g_cmd_io->flush();
        delay(2);
        for (uint32_t off = 0; off < FS_SECTOR_SIZE; off += 96u) {
            uint32_t chunk = FS_SECTOR_SIZE - off;
            if (chunk > 96u) chunk = 96u;
            b64_encode_block(sec_buf + off, chunk, b64);
            g_cmd_io->println(b64);
            TinyUSBDevice.task();
            wd_report(WD_CH_MAIN_LOOP);
            delay(1);
        }
        g_cmd_io->println(F("<<PIC_SEC_END>>"));
    } else {
        g_cmd_io->println(F("ERR GPIC: use W|R|I"));
    }
}


