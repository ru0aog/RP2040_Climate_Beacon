// ============================================================================
// src/serial_cmd.cpp — парсер CLI-команд, файлового обмена и KISS TNC
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "serial_cmd.h"
#include "config.h"
#include "diagnostics.h"
#include "beacon_state.h"
#include "board_init.h"
#include "rtc.h"
#include "storage/file_manager.h"
#include "storage/flash_store.h"
#include "storage/config_parser.h"
#include "storage/log_ring.h"       // log_ring_synth, log_ring_synth_len, log_ring_count    
#include "modes/mode_iface.h"       // MODE_RTTY/MODE_RSID  
#include "vfo/vfo.h"  
#include "vfo/si5351_driver.h"
#include "scheduler.h"              // TaskItem, scheduler_tasks, MAX_SCHEDULE_TASKS
#include "vfo/vfo_dds.h"            // DDS-тонгенератор на PLL_USB + CLOCK_GPOUT
#include "vfo/vfo_pdds.h"           // PIO-DDS: pll_sys автотюн + MASH на sm.clkdiv
#include "ui/gui_cmd.h"             // GTX/STMON — машинный интерфейс для панели
#include "ui/gui_status.h"          // gui_status_set_mon
#include "sensors/sensors.h"
#include "gps/gps.h"
#include "bt/bt_uart.h"
#include "keyer.h"
#include <hardware/flash.h>    
#include <pico/platform.h>          // XIP_BASE   
#include "tusb.h"                   // tud_cdc_available, tud_cdc_read_char
#include "hardware/vreg.h"
#include "hardware/structs/vreg_and_chip_reset.h"
#include "hardware/structs/ssi.h"
#include <Adafruit_TinyUSB.h>

extern BeaconRuntime rt;    
extern HwConfig hw_cfg;    
extern TxConfig tx_cfg;
extern void txloop_set(bool en);   // флаг непрерывной посылки (главный файл)    
extern uint32_t g_tx_freq_override; // 0 = частота задачи/дефолт (главный файл)      
extern uint8_t  g_tx_mode_override; // 0xFF = мода задачи/дефолт (главный файл)      
extern bool     g_rtty_invert;      // инверсия mark/space для RTTY (главный файл)  
extern char     g_tx_text[1024];    // текст посылки (главный файл, = CW_MAX_MSG)
extern uint16_t g_rsid_code;        // код RSID для RSIDTX (главный файл)
extern uint8_t  g_cw_wpm;           // скорость CW, WPM (главный файл)  
extern uint8_t  g_tx_wpm_override;  // WPM из CWTX/GTX — одноразовый (главный файл)  
extern uint16_t g_rtty_baud_x100; // RTTYTX baud x100 (главный файл)  
extern int16_t  g_rtty_shift_hz;  // RTTYTX разнос, <0 = INV (главный файл)  
extern bool kiss_enqueue_frame(const uint8_t* frame, uint16_t len);
extern void kiss_clear_queue(void);

static void cmd_fmap(void);         // определение в конце файла    

// ----------------------------------------------------------------------------    
// Приём строки    
// ----------------------------------------------------------------------------    
static char    s_line[600];
static uint16_t s_len = 0;   // буфер >255 — uint8_t переполнялся
  
// ----------------------------------------------------------------------------  
// Команды   (регистр не важен, Enter = '\n' или '\r')
// ----------------------------------------------------------------------------  
static void cmd_help() {
  g_cmd_io->println(F("--- Команды (? = HELP) ---"));
  g_cmd_io->println(F("-- Система --"));
  g_cmd_io->println(F("STATS   — состояние: state/usb/rtc/vfo/tx, clk_sys, vsel, паспорт"));
  g_cmd_io->println(F("SENSORS — состояние датчиков климата (DS18B20 / RTC)"));
  g_cmd_io->println(F("GPS     — статус GPS-модуля NEO, координаты, QTH-локатор и 1PPS"));
  g_cmd_io->println(F("PING    — heartbeat: ответ PONG (для GUI-панели)"));
  g_cmd_io->println(F("SCAN    — полный рескан I2C + пересборка DEVICES.TBL"));
  g_cmd_io->println(F("DEVICES — дамп DEVICES.TBL, DEVTABLE — таблица устройств"));
  g_cmd_io->println(F("REBOOT  — перезагрузка, WIPEDEV — стереть DEVICES.TBL"));
  g_cmd_io->println(F("CAL     — калибровка XOSC, EXTREME — автодетект потолка разгона"));
  g_cmd_io->println(F("-- RTC --"));
  g_cmd_io->println(F("TIME    — текущее время RTC"));
  g_cmd_io->println(F("SETTIME YYYY-MM-DD HH:MM:SS DOW — установка RTC (1=Пн..7=Вс)"));
  g_cmd_io->println(F("-- USB-диск / файлы --"));
  g_cmd_io->println(F("FMTEST  — самотест FAT-диска, FMTABLE — размеры файлов"));
  g_cmd_io->println(F("FMAP    — карта flash: firmware/free/log/store"));
  g_cmd_io->println(F("REENUM  — пере-энумерация диска (обновить файлы у хоста)"));
  g_cmd_io->println(F("-- Лог --"));
  g_cmd_io->println(F("SCHED — расписание задач"));
  g_cmd_io->println(F("LOGDUMP — вывод LOG.TXT, LOGTEST [n] [step_min] — тест-события"));
  g_cmd_io->println(F("-- DDS (топология GPOUT: pin 21/23/24/25) --"));
  g_cmd_io->println(F("DDSINIT — вход в TX-режим: pll_sys=192 MHz, pll_usb free"));
  g_cmd_io->println(F("DDSNEAR <freq_hz> — ближайшая частота: расчёт + запуск на pin_freq_out"));
  g_cmd_io->println(F("DDSRAW <pin> <refdiv> <fbdiv> <p1> <p2> <div_q8> [dstep] — раскладка + запуск"));
  g_cmd_io->println(F("DDSOFF  — стоп: gpout off, pll_usb -> 48 MHz"));
  g_cmd_io->println(F("-- PIO-DDS (топология PIO: любой не-GPOUT пин) --"));
  g_cmd_io->println(F("PDDS <freq_hz> | PDDS OFF — PIO-DDS тон, автотюн pll_sys"));
  g_cmd_io->println(F("-- Передача (все DDS-команды блокируются при TX) --"));
  g_cmd_io->println(F("TXTEST [freq_hz] — одна посылка (по умолч. 14.097 МГц)"));
  g_cmd_io->println(F("TXLOOP [freq_hz] — непрерывная JTTY-посылка, TXSTOP — стоп"));
  g_cmd_io->println(F("RTTYTX <freq_hz> [baud_x100 shift] [INV] <текст> — RTTY (shift<0=INV)"));
  g_cmd_io->println(F("RTTYLOOP <freq_hz> [INV] <текст> — RTTY-45 по кольцу до TXSTOP"));  
  g_cmd_io->println(F("RSIDTX <freq_hz> <код> — RSID-маркер (RTTY-45 = 39)"));  
  g_cmd_io->println(F("CWTX <freq_hz> [WPM] <текст> — CW-посылка (A1A)"));  
  g_cmd_io->println(F("CWLOOP <freq_hz> [WPM] <текст> — CW по кольцу до TXSTOP"));
  g_cmd_io->println(F("HELLTX <freq_hz> <текст> — Feld Hell посылка (122.5 бод)"));    
  g_cmd_io->println(F("HELLLOOP <freq_hz> <текст> — Feld Hell по кольцу до TXSTOP"));
  g_cmd_io->println(F("WHELLTX <freq_hz> <текст> — текст на водопаде (~30 с/симв.)"));    
  g_cmd_io->println(F("WHELLLOOP <freq_hz> <текст> — WHELL по кольцу до TXSTOP"));
  g_cmd_io->println(F("CARRIER <clk> <freq_hz> | CARRIER OFF — тестовая несущая (Si5351)"));  
}  
  
static void cmd_status() {
  const HwPassport* pp = flash_store_passport();

  uint32_t sys_hz   = clock_get_hz(clk_sys);
  uint32_t usb_hz   = clock_get_hz(clk_usb);
  uint32_t rtc_hz   = clock_get_hz(clk_rtc);
  uint32_t baudr    = ssi_hw->baudr & 0xFFu;
  uint32_t flash_hz = baudr ? (sys_hz / baudr) : 0;

  uint32_t vsel = (vreg_and_chip_reset_hw->vreg & VREG_AND_CHIP_RESET_VREG_VSEL_BITS)
                  >> VREG_AND_CHIP_RESET_VREG_VSEL_LSB;
  uint32_t vcore_mv = 550 + 50 * vsel;

  uint32_t up_sec = millis() / 1000;
  uint32_t up_h   = up_sec / 3600;
  uint32_t up_m   = (up_sec % 3600) / 60;
  uint32_t up_s   = up_sec % 60;

  // Строго 37 символов до '+' (разделитель '|' всегда на 38-й позиции)
  g_cmd_io->println(F("\r\n============================================================================"));
  g_cmd_io->println(F("                           СТАТУС СИСТЕМЫ RP2040"));
  g_cmd_io->println(F("-------------------------------------+--------------------------------------"));
  
  g_cmd_io->printf(" Состояние (state)   : %-13d | Uptime       : %02lu:%02lu:%02lu (%lu ms)\r\n",
                (int)rt.state, (unsigned long)up_h, (unsigned long)up_m, (unsigned long)up_s, (unsigned long)millis());
  g_cmd_io->printf(" USB подключен       : %-13s | Свободно ОЗУ : ~%u B\r\n",
                rt.usb_connected ? "YES" : "NO", (unsigned)rp2040.getFreeHeap());
  g_cmd_io->printf(" Время RTC валидно   : %-13s | Передача TX  : %s\r\n",
                rt.rtc_time_valid ? "YES" : "NO", rt.is_transmitting ? "ACTIVE" : "IDLE");
  g_cmd_io->printf(" VFO готов           : %-13s | Backend/Rev  : %d / %s\r\n",
                rt.vfo_ready ? "YES" : "NO", (int)rt.active_backend,
                vfo_get_reverse() ? "INV" : "NORM");
  g_cmd_io->printf(" Датчики готовы      : %-13s | Лог (зап/пот): %lu / %lu\r\n",
                rt.sensors_ready ? "YES" : "NO",
                (unsigned long)log_ring_count(), (unsigned long)log_ring_dropped());

  g_cmd_io->println(F("-------------------------------------+--------------------------------------"));
  g_cmd_io->println(F("                         ТАКТИРОВАНИЕ И ПИТАНИЕ"));
  g_cmd_io->println(F("-------------------------------------+--------------------------------------"));
  
  g_cmd_io->printf(" clk_sys : %9lu Hz (%3lu.%02lu MHz) | Vcore (vsel) : 0x%02lx (~%lu mV)\r\n",
                (unsigned long)sys_hz, (unsigned long)(sys_hz / 1000000), (unsigned long)((sys_hz % 1000000) / 10000),
                (unsigned long)vsel, (unsigned long)vcore_mv);
  g_cmd_io->printf(" clk_usb : %9lu Hz (%3lu.%02lu MHz) | clk_flash    : %lu Hz (div %lu)\r\n",
                (unsigned long)usb_hz, (unsigned long)(usb_hz / 1000000), (unsigned long)((usb_hz % 1000000) / 10000),
                (unsigned long)flash_hz, (unsigned long)baudr);
  g_cmd_io->printf(" clk_rtc : %9lu Hz              | XOSC (SET)   : %lu Hz (%+ld ppb)\r\n",
                (unsigned long)rtc_hz,
                (unsigned long)(calibrated_xosc_hz() + 0.5),
                (long)hw_cfg.xosc_corr_ppb);

  g_cmd_io->println(F("-------------------------------------+--------------------------------------"));
  g_cmd_io->println(F("                      АППАРАТНЫЙ ПАСПОРТ (FLASH)"));
  g_cmd_io->println(F("-------------------------------------+--------------------------------------"));
  
  if (pp) {
    g_cmd_io->printf(" Max sys : %9lu Hz (%3lu.%02lu MHz) | Загрузок (boots): %lu\r\n",
                  (unsigned long)pp->clk_sys_max_hz,
                  (unsigned long)(pp->clk_sys_max_hz / 1000000),
                  (unsigned long)((pp->clk_sys_max_hz % 1000000) / 10000),
                  (unsigned long)pp->boot_count);
    g_cmd_io->printf(" Max VCO : %9lu Hz (%4lu.%02lu MHz)| Сбросов WDT     : %lu\r\n",
                  (unsigned long)pp->pll_vco_max_hz,
                  (unsigned long)(pp->pll_vco_max_hz / 1000000),
                  (unsigned long)((pp->pll_vco_max_hz % 1000000) / 10000),
                  (unsigned long)pp->watchdog_resets);
    g_cmd_io->printf(" XOSC (паспорт)      : %+ld ppb\r\n",
                  (long)pp->xosc_corr_ppb);
  } else {
    g_cmd_io->println(F(" Данные аппаратного паспорта отсутствуют (не найдены во Flash)"));
  }
  sensors_print_stats();
  gps_print_stats();
  g_cmd_io->println(F("============================================================================\r\n"));
}

static void cmd_fmtable() {
static const char* names[FM_COUNT] =
  {"SET.TXT","TX.TXT","README.TXT","SHEM.GIF","DEVICES.TBL","LOG.TXT","PIC_00.BMP","PIC_01.BMP","PIC_02.BMP","PIC_03.BMP"};
  for (uint8_t i = 0; i < FM_COUNT; i++) {
    g_cmd_io->printf("%-12s size=%lu max=%lu\r\n", names[i],
      (unsigned long)fm_file_size((FmFileId)i),
      (unsigned long)fm_file_max_size((FmFileId)i));
  }
}

// Диагностика MSC: почему хост не видит диск  
static void cmd_fmtest() {  
  g_cmd_io->println(F("--- FMTEST ---"));  
  g_cmd_io->printf("TinyUSB mounted=%d\r\n", (int)TinyUSBDevice.mounted());  
  g_cmd_io->printf("MSC ready=%d\r\n", (int)fm_is_ready());    
  // Контрольные байты образа: boot-сектор должен начинаться с EB xx 90  
  const uint8_t* d = fm_disk_image();  
  g_cmd_io->printf("boot[0..2]=%02X %02X %02X (ожид. EB xx 90)\r\n",  
    d[0], d[1], d[2]);  
  g_cmd_io->printf("FAT sig[510]=%02X%02X (ожид. 55AA)\r\n", d[510], d[511]);  
  cmd_fmtable();  
}  
  
static void cmd_logdump() {      
  g_cmd_io->printf("--- LOG.TXT (%lu байт, %lu записей) ---\r\n",      
    (unsigned long)log_ring_synth_len(), (unsigned long)log_ring_count());      
  uint8_t buf[512];      
  // synth_len читаем в условии цикла: если во время печати прошёл замер    
  // (ST_MEASURE → log_ring_append), новая запись допечатается, а не обрежется    
  for (uint32_t off = 0; off < log_ring_synth_len(); ) {      
    uint32_t got = log_ring_synth(off, buf, sizeof(buf));      
    if (!got) break;      
    g_cmd_io->write(buf, got);      
    off += got;      
  }      
  g_cmd_io->println();      
}      
  
static void cmd_devices() {  
  const uint8_t* t = board_devices_table();  
  uint32_t n = board_devices_table_len();  
  g_cmd_io->printf("--- DEVICES.TBL (%lu байт) ---\r\n", (unsigned long)n);  
  for (uint32_t i = 0; i < n; i++) {  
    g_cmd_io->printf("%02X ", t[i]);  
    if ((i & 15) == 15) g_cmd_io->println();  
  }  
  g_cmd_io->println();  
}

// Таблица устройств — как printDeviceTable() в RP2040_beacon  
static void cmd_devtable() {  
  const uint8_t* t = board_devices_table();   // 6 слотов по 5 байт  
  static const char* names[6] =  
    {"device_SI", "device_DS", "device_BM",  
     "device_AH", "device_AT", "device_DL"};  
  
  g_cmd_io->println(F("=========================================================================="));  
  g_cmd_io->println(F("  Устройство   PIN SDA   PIN SCL   Wire No   Address     Имя"));  
  g_cmd_io->println(F("--------------------------------------------------------------------------"));  
  
  char buf[96];  
  for (uint8_t i = 0; i < 6; i++) {  
    const uint8_t* d = t + i * 5;  
    if (d[0] == 0) continue;   // слот пуст — строку пропускаем  
    snprintf(buf, sizeof(buf),  
             "  %-10s    %2u        %2u        %u        0x%02X       %s",  
             names[i], d[2], d[3], d[1], d[4], names[i]);  
    g_cmd_io->println(buf);  
  }  
  g_cmd_io->println(F("=========================================================================="));  
}  

static const char* sched_mode_name(uint8_t m) {    
  switch (m) {    
    case MODE_JTTY:      return "JTTY";    
    case MODE_RTTY:      return "RTTY";    
    case MODE_RSID:      return "RSID";    
    case MODE_CW:        return "CW";
    case MODE_HELL:      return "HELL";
    case MODE_WHELL:     return "WHEL";
    case MODE_AX25:      return "AX25";
    case MODE_OLIVIA:    return "OLIV";
    case MODE_CONTESTIA: return "CONT";
    case MODE_MFSK16:    return "MFSK";
    case MODE_THOR:      return "THOR";
    case MODE_NAVTEX:    return "NVTX";
    case MODE_DOMINOEX:  return "DOMX";
    case MODE_FSQ:       return "FSQ";
    case MODE_IFKP:      return "IFKP";
    case MODE_WSPR:      return "WSPR";
    case MODE_QRSS:      return "QRSS";
    case MODE_FT8:       return "FT8";
    case MODE_PSK31:     return "PSK";
    case MODE_SSTV:      return "SSTV";
    default:             return "?";    
  }    
}    
  
static void sched_days_str(uint8_t mask, char* out, size_t n) {    
  static const char* dn[7] = { "ПН","ВТ","СР","ЧТ","ПТ","СБ","ВС" };    
  if (!mask) { strncpy(out, "ЕЖЕДНЕВНО", n); out[n-1] = 0; return; }    
  out[0] = 0;    
  bool first = true;    
  for (uint8_t d = 0; d < 7; d++) {      
    if (mask & (1u << (d + 1))) {
      if (!first) strncat(out, ",", n - strlen(out) - 1);    
      strncat(out, dn[d], n - strlen(out) - 1);    
      first = false;    
    }    
  }    
}    
  
static void cmd_sched() {    
  const TaskItem* t = scheduler_tasks();    
  g_cmd_io->println(F("+-----+------+-----------+-------------+-----+-----------+-------+"));      
  g_cmd_io->println(F("| N   | мода | дни       |   окно      | инт | частота   | парам |"));      
  g_cmd_io->println(F("+-----+------+-----------+-------------+-----+-----------+-------+"));      
  for (uint8_t i = 0; i < MAX_SCHEDULE_TASKS; i++) {      
    if (!t[i].active) continue;      
    char days[24];      
    if (t[i].is_next) {
      strncpy(days, "NEXT", sizeof(days));
      days[sizeof(days) - 1] = 0;
    } else {
      sched_days_str(t[i].days, days, sizeof(days));      
    }
    char ivl[8];      
    if (t[i].interval_sec)      
      snprintf(ivl, sizeof(ivl), "S%u", (unsigned)t[i].interval_sec);  // пауза от конца TX, сек    
    else      
      snprintf(ivl, sizeof(ivl), "%u", (unsigned)t[i].interval_min);   // сетка, мин    
    g_cmd_io->printf("| %3u | %-4s | %-9s | %02u:%02u-%02u:%02u | %3s | %9lu | %5lu |\r\n",      
      i, sched_mode_name(t[i].mode), days,      
      t[i].start_hour, t[i].start_min,      
      t[i].end_hour,   t[i].end_min,      
      ivl,      
      (unsigned long)t[i].freq_hz,      
      (unsigned long)t[i].param);      
  }      
 

  g_cmd_io->println(F("+-----+------+-----------+-------------+-----+-----------+-------+"));
  int32_t delta_s = scheduler_next_due_sec();
  if (delta_s < 0) {    
    g_cmd_io->println(F("след. старт: нет активных задач"));    
    return;    
  }    
  if (delta_s == 0) {    
    g_cmd_io->println(F("след. старт: сейчас (слот активен)"));    
    return;    
  }    
  g_cmd_io->printf("след. старт через %02ld:%02ld:%02ld\r\n",    
                (long)(delta_s / 3600), (long)((delta_s / 60) % 60),    
                (long)(delta_s % 60));    
}    

// SETTIME YYYY-MM-DD HH:MM:SS DOW — установка времени RTC  
// DOW: 1=Пн ... 7=Вс. Пример: SETTIME 2026-12-06 12:00:00 7  
static void cmd_settime(const char* args) {  
  uint16_t y; uint8_t mo, d, h, mi, s, dow;  
  int n = sscanf(args, "%hu-%hhu-%hhu %hhu:%hhu:%hhu %hhu",  
                 &y, &mo, &d, &h, &mi, &s, &dow);  
  if (n != 7 || y < 2000 || y > 2099 || mo < 1 || mo > 12 ||  
      d < 1 || d > 31 || h > 23 || mi > 59 || s > 59 || dow < 1 || dow > 7) {  
    g_cmd_io->println(F("Формат: SETTIME YYYY-MM-DD HH:MM:SS DOW (1=Пн..7=Вс)"));  
    return;  
  }  
  // rtc_set_datetime сама сбрасывает OSF у DS3231 и ставит rt.rtc_time_valid    
  if (!rtc_set_datetime(y, mo, d, h, mi, s, dow)) {      
    g_cmd_io->println(F("SETTIME: ошибка записи в RTC"));      
    return;      
  }      
  // Readback — подтверждение реального содержимого регистров    
  uint16_t ry; uint8_t rmo, rd, rh, rmi, rs, rw;    
  if (rtc_get_datetime(&ry, &rmo, &rd, &rh, &rmi, &rs, &rw))    
    g_cmd_io->printf("OK: RTC %04u-%02u-%02u %02u:%02u:%02u dow=%u\n",    
                  ry, rmo, rd, rh, rmi, rs, rw);    
  else    
    g_cmd_io->println(F("SETTIME: записано, но readback не удался"));    
}    

// TIME — текущее время RTC  
static void cmd_time() {  
  uint16_t y; uint8_t mo, d, h, mi, s, w;  
  if (!rtc_get_datetime(&y, &mo, &d, &h, &mi, &s, &w)) {  
    g_cmd_io->println(F("RTC unavailable"));  
    return;  
  }  
  g_cmd_io->printf("%04u-%02u-%02u %02u:%02u:%02u dow=%u%s\n",  
                y, mo, d, h, mi, s, w,  
                rt.rtc_time_valid ? "" : " (INVALID)");  
}  

// SETGPS <lat> <lon> — запись координат со смартфона/панели в активный буфер GPS
static void cmd_setgps(const char* args) {
  if (!args || !*args) {
    g_cmd_io->println(F("ERR SETGPS: usage SETGPS <lat> <lon>"));
    return;
  }
  char* end1 = nullptr;
  double lat = strtod(args, &end1);
  if (end1 == args || !end1) {
    g_cmd_io->println(F("ERR SETGPS: invalid lat"));
    return;
  }
  while (*end1 == ' ' || *end1 == ',') end1++;
  char* end2 = nullptr;
  double lon = strtod(end1, &end2);
  if (end2 == end1) {
    g_cmd_io->println(F("ERR SETGPS: invalid lon"));
    return;
  }
  if (!gps_set_external(lat, lon)) {
    g_cmd_io->println(F("ERR SETGPS: out of range"));
    return;
  }
  gui_cmd_ggps();
}

// CARRIER <clk> <freq_hz> — непрерывная несущая на CLK0..CLK2    
// CARRIER OFF — погасить все выходы    
// Пример: CARRIER 0 14097000    
static void cmd_carrier(const char* args) {    
  if (!strncasecmp(args, "OFF", 3)) {    
    for (uint8_t c = 0; c < 3; c++) si5351_carrier(c, 0, false);    
    g_cmd_io->println(F("CARRIER off"));    
    return;    
  }    
  unsigned clk; unsigned long freq;      
  if (sscanf(args, "%u %lu", &clk, &freq) != 2 || clk > 2 ||      
      freq < 8000UL || freq > 225000000UL) {      
    g_cmd_io->println(F("Формат: CARRIER <clk 0..2> <freq_hz> | CARRIER OFF"));    
    return;    
  }    
  if (rt.active_backend != VFO_BACKEND_SI5351) {    
    g_cmd_io->println(F("CARRIER: backend != Si5351"));    
    return;    
  }    
  if (!si5351_carrier((uint8_t)clk, (uint64_t)freq * 1000ULL, true)) {    
    g_cmd_io->println(F("CARRIER: ошибка установки"));    
    return;    
  }    
  g_cmd_io->printf("CARRIER on: CLK%u %lu Hz\n", clk, freq);    
}    

// TXLOOP [freq_hz] — непрерывная JTTY-посылка до TXSTOP      
static void cmd_txloop(const char* args) {        
  if (rt.state != ST_IDLE) {        
    g_cmd_io->println(F("TXLOOP: автомат занят"));        
    return;        
  }        
  unsigned long f = 0;    
  sscanf(args, "%lu", &f);    
  if (f && (f < 8000UL || f > 256000000UL)) {    
    g_cmd_io->println(F("TXLOOP: freq вне 8 кГц..256 МГц"));    
    return;    
  }    
  g_tx_freq_override = (uint32_t)f;    
  txloop_set(true);        
  g_cmd_io->printf("TX: loop -> ST_TX_PREPARE f=%lu Hz (TXSTOP для остановки)\n",    
                f ? f : 14097000UL);    
  beacon_set_state(ST_TX_PREPARE);        
}        
    
// TXSTOP — остановить передачу (и снять loop-флаг)    
static void cmd_txstop() {      
  txloop_set(false);      
  beacon_request_tx_stop(TX_STOP_CMD);      
  g_cmd_io->println(F("TX: stop requested"));      
}      

// RTTYTX <freq_hz> [INV] <текст> — одна RTTY-45 посылка (45.45 бод, 170 Гц)  
// freq_hz = средняя частота между mark и space. INV — инверсия mark/space.  
// Пример: RTTYTX 14097000 TEST RU0AOG  
static void cmd_rttytx(const char* args) {  
  if (rt.state != ST_IDLE) {  
    g_cmd_io->println(F("RTTYTX: автомат занят"));  
    return;  
  }  
  unsigned long f = 0;  
  int n = sscanf(args, "%lu", &f);  
  if (n != 1 || f < 8000UL || f > 256000000UL) {  
    g_cmd_io->println(F("Формат: RTTYTX <freq_hz> [INV] <текст>"));  
    return;  
  }  
  // пропускаем число и пробелы    
  while (*args && *args != ' ') args++;    
  while (*args == ' ') args++;    
  // опциональные baud_x100 и shift_hz (shift<0 = INV); старый "INV" тоже принимаем  
  unsigned baud = 0; int shift = 0;  
  if (sscanf(args, "%u", &baud) == 1 && baud >= 1000 && baud <= 30000) {  
    while (*args && *args != ' ') args++;  
    while (*args == ' ') args++;  
    if (sscanf(args, "%d", &shift) == 1 && shift >= -2000 && shift <= 2000 && shift) {  
      while (*args && *args != ' ') args++;  
      while (*args == ' ') args++;  
    } else shift = 0;  
  } else baud = 0;  
  bool inv = false;    
  if (!strncasecmp(args, "INV ", 4)) { inv = true; args += 4; }    
  if (shift < 0) inv = true;              // -170 = INV — конвенция панели  
  g_rtty_baud_x100 = (uint16_t)baud;    
  g_rtty_shift_hz  = (int16_t)(shift ? shift : (inv ? -170 : 0));    
  if (!*args) {  
    g_cmd_io->println(F("RTTYTX: пустой текст"));  
    return;  
  }  
  strncpy(g_tx_text, args, sizeof(g_tx_text) - 1);  
  g_tx_text[sizeof(g_tx_text) - 1] = 0;  
  g_rtty_invert = inv;  
  g_tx_freq_override = (uint32_t)f;  
  g_tx_mode_override = MODE_RTTY;  
  g_cmd_io->printf("TX: RTTY -> ST_TX_PREPARE f=%lu Hz inv=%d text='%s'\n",  
                f, (int)inv, g_tx_text);  
  beacon_set_state(ST_TX_PREPARE);  
}  

// RTTYLOOP <freq_hz> [INV] <текст> — RTTY-45 по кольцу до TXSTOP    
// Тот же парсинг, что у RTTYTX, плюс txloop_set(true).    
static void cmd_rttyloop(const char* args) {    
  if (rt.state != ST_IDLE) {    
    g_cmd_io->println(F("RTTYLOOP: автомат занят"));    
    return;    
  }    
  unsigned long f = 0;    
  int n = sscanf(args, "%lu", &f);    
  if (n != 1 || f < 8000UL || f > 256000000UL) {    
    g_cmd_io->println(F("Формат: RTTYLOOP <freq_hz> [INV] <текст>"));    
    return;    
  }    
  // пропускаем число и пробелы    
  while (*args && *args != ' ') args++;    
  while (*args == ' ') args++;    
  bool inv = false;    
  if (!strncasecmp(args, "INV ", 4)) { inv = true; args += 4; }    
  if (!*args) {    
    g_cmd_io->println(F("RTTYLOOP: пустой текст"));    
    return;    
  }    
  strncpy(g_tx_text, args, sizeof(g_tx_text) - 1);    
  g_tx_text[sizeof(g_tx_text) - 1] = 0;    
  g_rtty_invert = inv;    
  g_tx_freq_override = (uint32_t)f;    
  g_tx_mode_override = MODE_RTTY;    
  txloop_set(true);    
  g_cmd_io->printf("TX: RTTY loop -> ST_TX_PREPARE f=%lu Hz inv=%d text='%s' (TXSTOP для остановки)\n",    
                f, (int)inv, g_tx_text);    
  beacon_set_state(ST_TX_PREPARE);    
}    

// RSIDTX <freq_hz> <код> — одиночный RSID-маркер (16 тонов MFSK)  
// Пример: RSIDTX 14097000 39  
static void cmd_rsidtx(const char* args) {  
  if (rt.state != ST_IDLE) {  
    g_cmd_io->println(F("RSIDTX: автомат занят"));  
    return;  
  }  
  unsigned long f = 0; unsigned code = 0;
  if (sscanf(args, "%lu %u", &f, &code) != 2 ||
      f < 8000UL || f > 256000000UL || code > 0x0FFF) {
    g_cmd_io->println(F("Формат: RSIDTX <freq_hz> <код 0..4095>"));
    return;
  }
  g_rsid_code = (uint16_t)code;
  g_tx_freq_override = (uint32_t)f;
  g_tx_mode_override = MODE_RSID;
  g_cmd_io->printf("TX: RSID -> ST_TX_PREPARE f=%lu Hz code=%u\n", f, code);
  beacon_set_state(ST_TX_PREPARE);
}


// CWTX <freq_hz> [WPM] <текст> — одна CW-посылка (A1A, on-off keying)
// WPM — скорость 5..40 на эту посылку (по умолчанию g_cw_wpm=20; не меняет дефолт)  
// Пример: CWTX 14097000 20 TEST RU0AOG
static void cmd_cwtx(const char* args) {    
  if (rt.state != ST_IDLE) {    
    g_cmd_io->println(F("CWTX: автомат занят"));    
    return;    
  }    
  unsigned long f = 0;    
  int n = sscanf(args, "%lu", &f);    
  if (n != 1 || f < 8000UL || f > 256000000UL) {    
    g_cmd_io->println(F("Формат: CWTX <freq_hz> [WPM] <текст>"));    
    return;    
  }    
  // пропускаем число и пробелы    
  while (*args && *args != ' ') args++;    
  while (*args == ' ') args++;    
  // опциональный WPM: число 5..40 перед текстом    
  unsigned wpm = 0;      
  if (sscanf(args, "%u", &wpm) == 1 && wpm >= 5 && wpm <= 40) {      
    while (*args && *args != ' ') args++;      
    while (*args == ' ') args++;      
    g_tx_wpm_override = (uint8_t)wpm;   // одноразовый — расписание не наследует  
  }      
  if (!*args) {      
    g_cmd_io->println(F("CWTX: пустой текст"));      
    return;      
  }      
  strncpy(g_tx_text, args, sizeof(g_tx_text) - 1);      
  g_tx_text[sizeof(g_tx_text) - 1] = 0;      
  g_tx_freq_override = (uint32_t)f;      
  g_tx_mode_override = MODE_CW;      
  g_cmd_io->printf("TX: CW -> ST_TX_PREPARE f=%lu Hz wpm=%u text='%s'\n",      
                f, (unsigned)(g_tx_wpm_override ? g_tx_wpm_override : g_cw_wpm), g_tx_text);      
  beacon_set_state(ST_TX_PREPARE);    
}    
  
// CWLOOP <freq_hz> [WPM] <текст> — CW по кольцу до TXSTOP    
static void cmd_cwloop(const char* args) {    
  if (rt.state != ST_IDLE) {    
    g_cmd_io->println(F("CWLOOP: автомат занят"));    
    return;    
  }    
  unsigned long f = 0;    
  int n = sscanf(args, "%lu", &f);    
  if (n != 1 || f < 8000UL || f > 256000000UL) {    
    g_cmd_io->println(F("Формат: CWLOOP <freq_hz> [WPM] <текст>"));    
    return;    
  }    
  while (*args && *args != ' ') args++;    
  while (*args == ' ') args++;    
  unsigned wpm = 0;      
  if (sscanf(args, "%u", &wpm) == 1 && wpm >= 5 && wpm <= 40) {      
    while (*args && *args != ' ') args++;      
    while (*args == ' ') args++;      
    g_tx_wpm_override = (uint8_t)wpm;   // одноразовый — расписание не наследует  
  }      
  if (!*args) {    
    g_cmd_io->println(F("CWLOOP: пустой текст"));    
    return;    
  }    
  strncpy(g_tx_text, args, sizeof(g_tx_text) - 1);    
  g_tx_text[sizeof(g_tx_text) - 1] = 0;    
  g_tx_freq_override = (uint32_t)f;    
  g_tx_mode_override = MODE_CW;    
  txloop_set(true);    
  g_cmd_io->printf("TX: CW loop -> ST_TX_PREPARE f=%lu Hz wpm=%u text='%s' (TXSTOP для остановки)\n",        
                f, (unsigned)(g_tx_wpm_override ? g_tx_wpm_override : g_cw_wpm), g_tx_text);        
  beacon_set_state(ST_TX_PREPARE);      
}      
  
// HELLTX <freq_hz> <текст> — одна посылка Feld Hell (122.5 бод, растр 7x14)  
// Только латиница/цифры/знаки из таблицы Feld Hell; текст <= 256 симв.  
// Пример: HELLTX 14097000 HELLO WORLD  
static void cmd_helltx(const char* args) {      
  if (rt.state != ST_IDLE) {      
    g_cmd_io->println(F("HELLTX: автомат занят"));      
    return;      
  }      
  unsigned long f = 0;      
  int n = sscanf(args, "%lu", &f);      
  if (n != 1 || f < 8000UL || f > 256000000UL) {      
    g_cmd_io->println(F("Формат: HELLTX <freq_hz> <текст>"));      
    return;      
  }      
  while (*args && *args != ' ') args++;      
  while (*args == ' ') args++;      
  if (!*args) {      
    g_cmd_io->println(F("HELLTX: пустой текст"));      
    return;      
  }      
  strncpy(g_tx_text, args, sizeof(g_tx_text) - 1);      
  g_tx_text[sizeof(g_tx_text) - 1] = 0;      
  g_tx_freq_override = (uint32_t)f;      
  g_tx_mode_override = MODE_HELL;      
  g_cmd_io->printf("TX: HELL -> ST_TX_PREPARE f=%lu Hz text='%s'\n",      
                f, g_tx_text);      
  beacon_set_state(ST_TX_PREPARE);      
}      
  
// HELLLOOP <freq_hz> <текст> — Feld Hell по кольцу до TXSTOP      
static void cmd_hellloop(const char* args) {      
  if (rt.state != ST_IDLE) {      
    g_cmd_io->println(F("HELLLOOP: автомат занят"));      
    return;      
  }      
  unsigned long f = 0;      
  int n = sscanf(args, "%lu", &f);      
  if (n != 1 || f < 8000UL || f > 256000000UL) {      
    g_cmd_io->println(F("Формат: HELLLOOP <freq_hz> <текст>"));      
    return;      
  }      
  while (*args && *args != ' ') args++;      
  while (*args == ' ') args++;      
  if (!*args) {      
    g_cmd_io->println(F("HELLLOOP: пустой текст"));      
    return;      
  }      
  strncpy(g_tx_text, args, sizeof(g_tx_text) - 1);      
  g_tx_text[sizeof(g_tx_text) - 1] = 0;      
  g_tx_freq_override = (uint32_t)f;      
  g_tx_mode_override = MODE_HELL;      
  txloop_set(true);      
  g_cmd_io->printf("TX: HELL loop -> ST_TX_PREPARE f=%lu Hz text='%s' (TXSTOP для остановки)\n",      
                f, g_tx_text);      
  beacon_set_state(ST_TX_PREPARE);      
}      
  
// WHELLTX <freq_hz> <текст> — текст на водопаде: 14 тонов x 200 Гц,  
// пиксель 300 мс, ~30 с/символ. Только латиница/цифры, текст <= 64.  
// Пример: WHELLTX 7065000 RU0AOG  
static void cmd_whelltx(const char* args) {      
  if (rt.state != ST_IDLE) {      
    g_cmd_io->println(F("WHELLTX: автомат занят"));      
    return;      
  }      
  unsigned long f = 0;      
  int n = sscanf(args, "%lu", &f);      
  if (n != 1 || f < 8000UL || f > 256000000UL) {      
    g_cmd_io->println(F("Формат: WHELLTX <freq_hz> <текст>"));      
    return;      
  }      
  while (*args && *args != ' ') args++;      
  while (*args == ' ') args++;      
  if (!*args) {      
    g_cmd_io->println(F("WHELLTX: пустой текст"));      
    return;      
  }      
  strncpy(g_tx_text, args, sizeof(g_tx_text) - 1);      
  g_tx_text[sizeof(g_tx_text) - 1] = 0;      
  g_tx_freq_override = (uint32_t)f;      
  g_tx_mode_override = MODE_WHELL;      
  g_cmd_io->printf("TX: WHELL -> ST_TX_PREPARE f=%lu Hz text='%s'\n",      
                f, g_tx_text);      
  beacon_set_state(ST_TX_PREPARE);      
}      
  
// WHELLLOOP <freq_hz> <текст> — WHELL по кольцу до TXSTOP      
static void cmd_whellloop(const char* args) {      
  if (rt.state != ST_IDLE) {      
    g_cmd_io->println(F("WHELLLOOP: автомат занят"));      
    return;      
  }      
  unsigned long f = 0;      
  int n = sscanf(args, "%lu", &f);      
  if (n != 1 || f < 8000UL || f > 256000000UL) {      
    g_cmd_io->println(F("Формат: WHELLLOOP <freq_hz> <текст>"));      
    return;      
  }      
  while (*args && *args != ' ') args++;      
  while (*args == ' ') args++;      
  if (!*args) {      
    g_cmd_io->println(F("WHELLLOOP: пустой текст"));      
    return;      
  }      
  strncpy(g_tx_text, args, sizeof(g_tx_text) - 1);      
  g_tx_text[sizeof(g_tx_text) - 1] = 0;      
  g_tx_freq_override = (uint32_t)f;      
  g_tx_mode_override = MODE_WHELL;      
  txloop_set(true);      
  g_cmd_io->printf("TX: WHELL loop -> ST_TX_PREPARE f=%lu Hz text='%s' (TXSTOP для остановки)\n",      
                f, g_tx_text);      
  beacon_set_state(ST_TX_PREPARE);      
}      
  
// ----------------------------------------------------------------------------    
// Диспетчер    
// ----------------------------------------------------------------------------       

static void cmd_logtest(const char* arg);   // определена ниже   
  

// DDSINIT — вход в режим передачи: pll_sys=192 МГц (vsel=1.15 В),    
// clk_usb=48 МГц от pll_sys, pll_usb свободен под ВЧ-синтез.    
static void cmd_ddsinit() {      
  if (active_topology != DDS_TOPO_GPOUT) {      
    g_cmd_io->println(F("DDSINIT: топология не GPOUT (PIN_FREQ_OUT не 21/23/24/25)"));      
    return;      
  }      
  if (rt.is_transmitting) {      
    g_cmd_io->println(F("DDSINIT: TX активен — сначала TXSTOP"));      
    return;      
  }    
  if (vfo_dds_running()) {    
    g_cmd_io->println(F("DDSINIT: DDS уже работает — сначала DDSOFF"));    
    return;    
  }    
  if (!vfo_dds_enter()) {    
    g_cmd_io->println(F("DDSINIT: ошибка пересадки клоков"));    
    return;    
  }    
  g_cmd_io->println(F("DDS init: pll_sys=192 MHz, clk_usb/adc/rtc <- pll_sys, pll_usb free"));  
}    
  
// DDSNEAR <freq_hz> — поиск ближайшей раскладки + запуск несущей на GP21.  
// Если генерация активна — сначала гасится (vfo_dds_exit), затем новая раскладка.  
static void cmd_ddsnear(const char* arg) {    
  unsigned long f = 0;    
  if (sscanf(arg, "%lu", &f) != 1 || f < 499UL || f > 255000000UL) {    
    g_cmd_io->println(F("Формат: DDSNEAR <freq_hz 500..255000000>"));    
    return;    
  }    
  if (active_topology != DDS_TOPO_GPOUT) {        
    g_cmd_io->println(F("DDSNEAR: топология не GPOUT — используй PDDS"));        
    return;        
  }        
  if (rt.is_transmitting) {        
    g_cmd_io->println(F("DDSNEAR: TX активен — сначала TXSTOP"));        
    return;        
  }        
  DdsPlan p = vfo_dds_find_nearest((uint32_t)f);      
  if (!p.valid) {      
    g_cmd_io->println(F("DDSNEAR: нет решения"));      
    return;      
  }      
  if (!vfo_dds_inited()) {      
    g_cmd_io->println(F("DDSNEAR: сначала DDSINIT — pll_usb занят clk_usb"));      
    return;      
  }      
  // Гасим предыдущую генерацию, если была — чистое состояние перед pll_init      
  if (vfo_dds_running()) {      
    vfo_dds_exit();      
    g_cmd_io->println(F("DDSNEAR: предыдущая генерация остановлена"));      
  }      
  // Применяем найденную раскладку на пин из SET.TXT    
  if (!vfo_dds_tune_raw((uint8_t)hw_cfg.pin_freq_out, &p.pll)) {      
    g_cmd_io->println(F("DDSNEAR: tune_raw отклонил раскладку"));      
    return;      
  }
  uint32_t xosc = (uint32_t)calibrated_xosc_hz();   // тот же источник, что в солвере  
  uint32_t vco_hz = (uint32_t)((uint64_t)xosc * p.pll.fbdiv /      
                               (p.pll.refdiv ? p.pll.refdiv : 1));      
  g_cmd_io->printf("f=%lu -> pll_usb: refdiv=%lu fbdiv=%lu p1=%lu p2=%lu VCO=%lu MHz\r\n",    
                f,    
                (unsigned long)p.pll.refdiv,    
                (unsigned long)p.pll.fbdiv,    
                (unsigned long)p.pll.p1,    
                (unsigned long)p.pll.p2,    
                (unsigned long)(vco_hz / 1000000UL));    
  g_cmd_io->printf("  gpout_div=%lu.%02lu f_act=%lu Hz err=%+ld Hz %s\r\n",    
                (unsigned long)(p.pll.gpout_div_q8 >> 8),    
                (unsigned long)((p.pll.gpout_div_q8 & 0xFF) * 100 / 256),    
                (unsigned long)p.f_act_hz,    
                (long)p.err_hz,    
                p.clean ? "CLEAN" : "");    
  g_cmd_io->printf("DDS on: pin=%d f_act=%ld Hz (DDSOFF для остановки)\r\n",
                (int)hw_cfg.pin_freq_out, (long)vfo_dds_carrier_hz());
}    
  
// DDSRAW <pin> <refdiv> <fbdiv> <p1> <p2> <div_q8> — раскладка + запуск несущей.  
static void cmd_ddsraw(const char* arg) {  
  unsigned long pin = 0, rd = 0, fb = 0, p1 = 0, p2 = 0, dq8 = 0, dst = 0;    
  int n = sscanf(arg, "%lu %lu %lu %lu %lu %lu %lu",    
                 &pin, &rd, &fb, &p1, &p2, &dq8, &dst);    
  if (n < 6) {      
    g_cmd_io->println(F("Формат: DDSRAW <pin 21/23/24/25> <refdiv> <fbdiv> <p1> <p2> <div_q8> [dither_step 0..4294967295]"));      
    return;    
  }    
  if (active_topology != DDS_TOPO_GPOUT) {      
    g_cmd_io->println(F("DDSRAW: топология не GPOUT — используй PDDS"));      
    return;      
  }      
  if (rt.is_transmitting) {      
    g_cmd_io->println(F("DDSRAW: TX активен — сначала TXSTOP"));      
    return;      
  }      
  if (!vfo_dds_pin_valid((uint8_t)pin)) {    
    g_cmd_io->println(F("DDSRAW: pin не GPOUT — только 21/23/24/25"));    
    return;    
  }    
  if (!vfo_dds_inited()) {      
    g_cmd_io->println(F("DDSRAW: сначала DDSINIT — иначе pll_usb занят clk_usb"));      
    return;      
  }    
  if (vfo_dds_running()) {      
    vfo_dds_exit();   // гасим предыдущую раскладку, как в DDSNEAR      
  }    
  DdsPllConfig pll; memset(&pll, 0, sizeof(pll));    
  pll.refdiv = rd; pll.fbdiv = fb; pll.p1 = p1; pll.p2 = p2;    
  pll.gpout_div_q8 = (uint32_t)dq8;    
  pll.dither_step  = (uint32_t)dst;   // 0 = без дизера (по умолчанию)    
  if (!vfo_dds_tune_raw((uint8_t)pin, &pll)) {  
    g_cmd_io->println(F("DDSRAW: параметры вне допустимых диапазонов (DDSINIT выполнен?)"));  
    return;  
  }  
  g_cmd_io->printf("DDS raw on: pin=%lu f_act=%ld Hz (DDSOFF для остановки)\r\n",  
                pin, (long)vfo_dds_carrier_hz());  
}  

static void cmd_ddsoff() {      
  if (rt.is_transmitting) {      
    g_cmd_io->println(F("DDSOFF: TX активен — сначала TXSTOP"));      
    return;      
  }      
  vfo_dds_exit();    
  g_cmd_io->println(F("DDS off: gpout off, pll_usb -> 48 MHz (pll_sys 192 MHz сохраняется)"));    
}  

// PDDS <freq_hz> — одиночный тон PIO-DDS на pin_freq_out: автотюн pll_sys    
// + MASH-дизер sm.clkdiv. Только при топологии DDS_TOPO_PIO.    
// PDDS OFF — стоп (SM off, pll_sys -> номинал).    
static void cmd_pdds(const char* arg) {      
  if (active_topology != DDS_TOPO_PIO) {      
    g_cmd_io->println(F("PDDS: топология не PIO (PIN_FREQ_OUT = GPOUT-пин?)"));      
    return;      
  }      
  if (rt.is_transmitting) {      
    g_cmd_io->println(F("PDDS: TX активен — сначала TXSTOP"));      
    return;      
  }    
  if (!strncasecmp(arg, "OFF", 3)) {    
    vfo_pdds_operation_set(false);    
    vfo_pdds_clk_boost_exit();    
    g_cmd_io->println(F("PDDS off: SM off, pll_sys -> номинал"));    
    return;    
  }    
  unsigned long f = 0;    
  if (sscanf(arg, "%lu", &f) != 1 || f < 1000UL || f > 30000000UL) {    
    g_cmd_io->println(F("Формат: PDDS <freq_hz 1k..30M> | PDDS OFF"));    
    return;    
  }    
  if (!vfo_pdds_init((uint32_t)f, 0.0, true)) {   // однотоновый тест — snap разрешён
    g_cmd_io->println(F("PDDS: init failed (pll_sys автотюн не нашёл раскладку)"));
    return;    
  }    
  vfo_pdds_set_tone_instant(0);    
  vfo_pdds_operation_set(true);    
  g_cmd_io->printf("PDDS on: pin=%d f=%lu Hz clk_sys=%llu (PDDS OFF для остановки)\r\n",    
                (int)hw_cfg.pin_freq_out, f,    
                (unsigned long long)pdds_current_clk_sys_hz);    
}

static const char* sysmode_name_str(SysOpMode m) {
  switch (m) {
    case SYS_MODE_CW:   return "CW";
    case SYS_MODE_APRS: return "APRS";
    default:            return "BEACON";
  }
}

static void cmd_sysmode(const char* args) {
  if (!args || !*args) {
    SysOpMode cur = sysmode_get();
    g_cmd_io->printf("SYSMODE=%s locked=%d aprs_freq=%lu aprs_baud=%u\r\n",
                     sysmode_name_str(cur),
                     sysmode_is_hw_locked() ? 1 : 0,
                     (unsigned long)hw_cfg.aprs_freq_hz,
                     (unsigned)hw_cfg.aprs_baud);
    return;
  }
  SysOpMode target;
  if      (!strcasecmp(args, "BEACON") || !strcmp(args, "0")) target = SYS_MODE_BEACON;
  else if (!strcasecmp(args, "CW")     || !strcmp(args, "1")) target = SYS_MODE_CW;
  else if (!strcasecmp(args, "APRS")   || !strcmp(args, "2")) target = SYS_MODE_APRS;
  else {
    g_cmd_io->println(F("ERR SYSMODE: usage SYSMODE [BEACON|CW|APRS]"));
    return;
  }
  if (!sysmode_set(target)) {
    g_cmd_io->println(F("ERR SYSMODE: locked to CW by PIN_MODE_SW=LOW"));
    return;
  }
  if (target == SYS_MODE_APRS) {
    kiss_clear_queue();
    g_cmd_io->printf("OK: SYSMODE=APRS (KISS TNC freq=%lu baud=%u; exit: 0xC0 0xFF 0xC0)\r\n",
                     (unsigned long)hw_cfg.aprs_freq_hz,
                     (unsigned)hw_cfg.aprs_baud);
    g_cmd_io->flush();
    gui_status_set_mon(false); // тихий бинарный канал для APRSdroid / PinPoint APRS
  } else {
    kiss_clear_queue();
    g_cmd_io->printf("OK: SYSMODE=%s\r\n", sysmode_name_str(target));
  }
}

static void serial_cmd_exec(char* cmd) {          
  // обрезка пробелов, верхний регистр    
  while (*cmd == ' ') cmd++;    
  for (char* p = cmd; *p && *p != ' '; p++) *p = toupper(*p);
  if (!*cmd) return;    
  
  // Эхо команды с меткой времени: ЧЧ:ММ:СС>>КОМАНДА  
  {  
    uint16_t y; uint8_t mo, d, h, mi, s, wd;  
    if (rtc_get_datetime(&y, &mo, &d, &h, &mi, &s, &wd)) {  
      g_cmd_io->printf("%02u:%02u:%02u>>%s\r\n", h, mi, s, cmd);  
    } else {  
      uint32_t up = millis() / 1000;  
      g_cmd_io->printf("%02lu:%02lu:%02lu>>%s\r\n",  
                    (unsigned long)(up / 3600) % 24,  
                    (unsigned long)(up / 60) % 60,  
                    (unsigned long)(up % 60), cmd);  
    }  
  }  
  
  if      (!strcmp(cmd, "HELP") || !strcmp(cmd, "?"))  cmd_help();  
  else if (!strcmp(cmd, "PING"))   g_cmd_io->println(F("PONG"));  // heartbeat панели  
  else if (!strncmp(cmd, "SYSMODE", 7) && (cmd[7] == ' ' || cmd[7] == 0)) {
            const char* a = cmd + 7;
            while (*a == ' ') a++;
            cmd_sysmode(a); }
  else if (!strcmp(cmd, "STATS"))  cmd_status();
  else if (!strcmp(cmd, "SENSORS")) sensors_print_stats();
  else if (!strcmp(cmd, "GPS"))    gps_print_stats();
  else if (!strcmp(cmd, "GGPS"))   gui_cmd_ggps();
  else if (!strncmp(cmd, "SETGPS", 6) && (cmd[6] == ' ' || cmd[6] == 0)) {
            const char* a = cmd + 6;
            while (*a == ' ') a++;
            cmd_setgps(a); }
  else if (!strncmp(cmd, "GPIC", 4) && (cmd[4] == ' ' || cmd[4] == 0)) {
            const char* a = cmd + 4;
            while (*a == ' ') a++;
            gui_cmd_gpic((char*)a); }
  else if (!strcmp(cmd, "DIAG"))   diag_print_log();
  else if (!strcmp(cmd, "GTXREAD")) {
            gui_cmd_gtxread(); }
  else if (!strcmp(cmd, "GSETREAD")) {
            gui_cmd_gsetread(); }
  else if (!strncmp(cmd, "GTX", 3) && (cmd[3] == ' ' || cmd[3] == 0)) {  
            const char* a = cmd + 3;  
            while (*a == ' ') a++;  
            gui_cmd_gtx((char*)a); }  
  else if (!strncmp(cmd, "STMON", 5) && (cmd[5] == ' ' || cmd[5] == 0)) {  
            const char* a = cmd + 5;  
            while (*a == ' ') a++;  
            gui_cmd_stmon((char*)a); }
  else if (!strncmp(cmd, "GREV", 4) && (cmd[4] == ' ' || cmd[4] == 0)) {  
            const char* a = cmd + 4;  
            while (*a == ' ') a++;  
            gui_cmd_grev((char*)a); }
  else if (!strncmp(cmd, "GFREQ", 5) && (cmd[5] == ' ' || cmd[5] == 0)) {  
            const char* a = cmd + 5;  
            while (*a == ' ') a++;  
            gui_cmd_gfreq((char*)a); }
  else if (!strncmp(cmd, "GAPRS", 5) && (cmd[5] == ' ' || cmd[5] == 0)) {
            const char* a = cmd + 5;
            while (*a == ' ') a++;
            gui_cmd_gaprs((char*)a); }
  else if (!strcmp(cmd, "SCAN"))    { board_init(BI_FULL_SCAN); cmd_devtable(); }    
  else if (!strcmp(cmd, "DEVTABLE")) cmd_devtable();    
  else if (!strcmp(cmd, "DEVICES")) cmd_devices();  
  else if (!strcmp(cmd, "FMTEST"))  cmd_fmtest();
  else if (!strcmp(cmd, "REENUM")) {fm_request_reenum();    
    g_cmd_io->println(F("re-enum запрошен: диск отключится и подключится заново,"    
                     " COM-порт упадёт на ~1 с"));}
  else if (!strcmp(cmd, "FMAP"))    cmd_fmap();
  else if (!strcmp(cmd, "FMTABLE")) cmd_fmtable();  
  else if (!strcmp(cmd, "LOGDUMP")) cmd_logdump();
  else if (!strncmp(cmd, "LOGTEST", 7)) {    
            const char* a = cmd + 7;    
            while (*a == ' ') a++;    
            cmd_logtest(a); }    
  else if (!strcmp(cmd, "SCHED"))   cmd_sched();    
  else if (!strcmp(cmd, "CAL"))     board_init(BI_DDS_CAL);  
  else if (!strcmp(cmd, "EXTREME")) board_init(BI_EXTREME);  
  else if (!strncmp(cmd, "TXTEST", 6)) {        
            if (rt.state != ST_IDLE) {        
              g_cmd_io->println(F("TXTEST: автомат занят"));        
            } else {    
              const char* a = cmd + 6;    
              while (*a == ' ') a++;    
              unsigned long f = 0;    
              sscanf(a, "%lu", &f);    
              if (f && (f < 8000UL || f > 256000000UL)) {    
                g_cmd_io->println(F("TXTEST: freq вне 8 кГц..256 МГц"));    
              } else {    
                g_tx_freq_override = (uint32_t)f;    
                g_cmd_io->printf("TX: -> ST_TX_PREPARE f=%lu Hz\n",    
                              f ? f : 14097000UL);    
                beacon_set_state(ST_TX_PREPARE);    
              }    
            } }        
  else if (!strncmp(cmd, "TXLOOP", 6)) {        
            const char* a = cmd + 6;        
            while (*a == ' ') a++;        
            cmd_txloop(a); }        
  else if (!strncmp(cmd, "RTTYTX", 6)) {    
            const char* a = cmd + 6;    
            while (*a == ' ') a++;    
            cmd_rttytx(a); }    
  else if (!strncmp(cmd, "RTTYLOOP", 8)) {    
            const char* a = cmd + 8;    
            while (*a == ' ') a++;    
            cmd_rttyloop(a); }    
  else if (!strncmp(cmd, "RSIDTX", 6)) {    
            const char* a = cmd + 6;    
            while (*a == ' ') a++;    
            cmd_rsidtx(a); }    
  else if (!strncmp(cmd, "CWLOOP", 6)) {    
            const char* a = cmd + 6;    
            while (*a == ' ') a++;    
            cmd_cwloop(a); }    
  else if (!strncmp(cmd, "CWTX", 4)) {      
            const char* a = cmd + 4;      
            while (*a == ' ') a++;      
            cmd_cwtx(a); }      
  else if (!strncmp(cmd, "HELLLOOP", 8)) {      
            const char* a = cmd + 8;      
            while (*a == ' ') a++;      
            cmd_hellloop(a); }      
  else if (!strncmp(cmd, "HELLTX", 6)) {      
            const char* a = cmd + 6;      
            while (*a == ' ') a++;      
            cmd_helltx(a); }      
  else if (!strncmp(cmd, "WHELLLOOP", 9)) {      
            const char* a = cmd + 9;      
            while (*a == ' ') a++;      
            cmd_whellloop(a); }      
  else if (!strncmp(cmd, "WHELLTX", 7)) {      
            const char* a = cmd + 7;      
            while (*a == ' ') a++;      
            cmd_whelltx(a); }      
  else if (!strcmp(cmd, "TXSTOP"))  cmd_txstop();        
  else if (!strncmp(cmd, "SETTIME", 7)) {      
            // пропускаем "SETTIME" и пробелы перед аргументами      
            const char* a = cmd + 7;      
            while (*a == ' ') a++;      
            cmd_settime(a); }      
  else if (!strcmp(cmd, "TIME"))    cmd_time();    
  else if (!strncmp(cmd, "CARRIER", 7)) {      
            const char* a = cmd + 7;      
            while (*a == ' ') a++;      
            cmd_carrier(a); }      
  else if (!strcmp(cmd, "DDSINIT")) cmd_ddsinit();  
  else if (!strncmp(cmd, "DDSNEAR", 7)) {  
            const char* a = cmd + 7;  
            while (*a == ' ') a++;  
            cmd_ddsnear(a); }  
  else if (!strncmp(cmd, "DDSRAW", 6)) {  
            const char* a = cmd + 6;  
            while (*a == ' ') a++;  
            cmd_ddsraw(a); }  
  else if (!strcmp(cmd, "DDSOFF")) cmd_ddsoff();
  else if (!strncmp(cmd, "PDDSNODES", 9)) {  
            const char* a = cmd + 9;  
            while (*a == ' ') a++;  
            unsigned long f1 = 0, f2 = 0;  
            if (sscanf(a, "%lu %lu", &f1, &f2) != 2 || !f1 || f2 <= f1) {  
              g_cmd_io->println(F("Формат: PDDSNODES <f_start_hz> <f_end_hz>"));  
            } else {  
              vfo_pdds_scan_nodes(f1, f2);  
            } 
          }
  else if (!strncmp(cmd, "PDDS", 4)) {    
            const char* a = cmd + 4;    
            while (*a == ' ') a++;    
            cmd_pdds(a); }
  else if (!strcmp(cmd, "REBOOT"))  { g_cmd_io->println("reboot...");  
                                      rtc_save_epoch();        // epoch -> паспорт  
                                      flash_store_commit();    // дожать запись ДО ребута  
                                      g_cmd_io->flush();  
                                      tud_disconnect();        // штатный detach  
                                      delay(200);  
                                      rp2040.reboot(); }
  else if (!strcmp(cmd, "WIPEDEV")) { static const uint8_t z = 0;  
                                      fm_file_write(FM_DEVICES, &z, 0);    
                                      g_cmd_io->println("DEVICES.TBL cleared"); }      
  else g_cmd_io->printf("? '%s' — HELP для списка\r\n", cmd);  
}  
  
// ----------------------------------------------------------------------------  
void serial_cmd_init() {  
  g_cmd_io->printf("\r\n%s %s (%s)\r\n", BCN_NAME, BCN_VER, BCN_DAT);
  g_cmd_io->println(F("HELP — список команд"));  
}  

static void feed_kiss_byte(uint8_t b) {
  static uint8_t  s_kiss_buf[160];
  static uint16_t s_kiss_len = 0;
  static bool     s_in_frame = false;
  static bool     s_escape   = false;

  if (b == 0xC0u) { // FEND — граница KISS-фрейма
    if (s_in_frame && s_kiss_len >= 1u) {
      uint8_t kcmd = s_kiss_buf[0] & 0x0Fu;
      if (s_kiss_buf[0] == 0xFFu) {
        // Стандартный KISS Return (0xC0 0xFF 0xC0) — выход из режима АПРС в МАЯК
        kiss_clear_queue();
        sysmode_set(SYS_MODE_BEACON);
        s_in_frame = false;
        s_kiss_len = 0;
        s_escape   = false;
        g_cmd_io->println(F("OK: SYSMODE=BEACON (KISS exit)"));
        return;
      } else if (kcmd == 0x00u && s_kiss_len > 1u) {
        // Данные AX.25 (порт 0, команда 0x00) -> в очередь передачи
        kiss_enqueue_frame(s_kiss_buf + 1, (uint16_t)(s_kiss_len - 1u));
      }
      // Команды 0x01..0x06 (TXDELAY, P, SLOTTIME, FULLDUPLEX) принимаются молча
    }
    s_in_frame = true;
    s_kiss_len = 0;
    s_escape   = false;
    return;
  }

  if (!s_in_frame) return;

  if (b == 0xDBu) { // FESC
    s_escape = true;
    return;
  }
  if (s_escape) {
    s_escape = false;
    if      (b == 0xDCu) b = 0xC0u; // TFEND
    else if (b == 0xDDu) b = 0xDBu; // TFESC
  }
  if (s_kiss_len < sizeof(s_kiss_buf)) {
    s_kiss_buf[s_kiss_len++] = b;
  }
}

static void feed_cmd_char(char c) {
  if (sysmode_aprs_mode()) {
    feed_kiss_byte((uint8_t)c);
    return;
  }

  static uint8_t s_upload_mode = 0; // 0 = нет, 1 = TX.TXT, 2 = SET.TXT
  uint8_t* const s_upload_buf = (uint8_t*)g_txt_work_buf;
  const uint16_t s_upload_cap = 4076u;
  static uint16_t s_upload_len = 0;

  if (c == '\r' || c == '\n') {
    if (s_upload_mode != 0) {
      s_line[s_len] = 0;
      s_len = 0;
      if (!strcmp(s_line, "<<TX_BEGIN>>") || !strcmp(s_line, "<<SET_BEGIN>>")) {
        return;
      }
      if (s_upload_mode == 1 && !strcmp(s_line, "<<TX_END>>")) {
        s_upload_mode = 0;
        gui_cmd_gtxwrite_commit(s_upload_buf, s_upload_len);
        s_upload_len = 0;
        return;
      }
      if (s_upload_mode == 2 && !strcmp(s_line, "<<SET_END>>")) {
        s_upload_mode = 0;
        gui_cmd_gsetwrite_commit(s_upload_buf, s_upload_len);
        s_upload_len = 0;
        return;
      }
      size_t l = strlen(s_line);
      if (s_upload_len + l + 2 <= s_upload_cap) {
        memcpy(s_upload_buf + s_upload_len, s_line, l);
        s_upload_len += (uint16_t)l;
        s_upload_buf[s_upload_len++] = '\r';
        s_upload_buf[s_upload_len++] = '\n';
      }
      return;
    }
    if (s_len) {
      s_line[s_len] = 0;
      const char* p = s_line;
      while (*p == ' ') p++;
      if (!strcasecmp(p, "GTXWRITE")) {
        s_upload_mode = 1;
        s_upload_len = 0;
        s_len = 0;
        g_cmd_io->println(F("READY GTXWRITE (send lines until <<TX_END>>)"));
        return;
      }
      if (!strcasecmp(p, "GSETWRITE")) {
        s_upload_mode = 2;
        s_upload_len = 0;
        s_len = 0;
        g_cmd_io->println(F("READY GSETWRITE (send lines until <<SET_END>>)"));
        return;
      }
      serial_cmd_exec(s_line);
      s_len = 0;
    }
  } else if (c == '\b' || c == 127) {
    if (s_len) s_len--;
  } else if (s_len < sizeof(s_line) - 1) {
    s_line[s_len++] = c;
  }
}

void serial_cmd_poll() {
  // Перепечатка баннера, когда хост поднял DTR (открыл терминал)
  static bool was_conn = false;
  bool conn = tud_cdc_connected();
  if (conn && !was_conn) serial_cmd_init();
  was_conn = conn;

  if (tud_cdc_available()) {
    bt_uart_set_active(false);
    while (tud_cdc_available()) {
      feed_cmd_char((char)tud_cdc_read_char());
    }
  }

  Stream* bt = bt_uart_stream();
  if (bt && bt->available()) {
    bt_uart_set_active(true);
    while (bt->available()) {
      feed_cmd_char((char)bt->read());
    }
  }
}

// ----------------------------------------------------------------------------    
// FMAP — RLE-сканер flash: диапазоны секторов с одинаковым статусом.    
// Только чтение через XIP — erase/program не используется.    
// Порт cli_fmap() из af_cli.cpp (RP2040_audio_dsp).    
// ----------------------------------------------------------------------------    
  
typedef enum {        
    FM_FW,          // прошивка        
    FM_FREE,        // пусто (всё 0xFF)        
    FM_PIC_DATA,    // пользовательская картинка PIC_00.BMP (#0)
    FM_LOG_EMPTY,   // регион лога, пустой        
    FM_LOG_DATA,    // регион лога, есть данные        
    FM_STORE,       // слоты flash_store (SET/TX/DEVICES/PASSPORT)        
    FM_DATA,        // данные вне известных регионов        
} fmap_class_t;
  
static fmap_class_t fmap_classify(uint32_t off, bool empty) {        
    const uint32_t store_off = PICO_FLASH_SIZE_BYTES - FS_STORE_BYTES;        
    const uint32_t pic_off   = flash_pic_region_off();
    if (off >= store_off) return FM_STORE;        
    if (off >= FS_LOG_FLASH_OFF &&        
        off <  FS_LOG_FLASH_OFF + FS_LOG_FLASH_LEN)        
        return empty ? FM_LOG_EMPTY : FM_LOG_DATA;        
    if (off >= pic_off && off < FS_LOG_FLASH_OFF)
        return empty ? FM_FREE : FM_PIC_DATA;
    if (empty) return FM_FREE;        
    return (off < pic_off) ? FM_FW : FM_DATA;        
}        
  
static const char* fmap_name(fmap_class_t c) {    
    switch (c) {    
        case FM_FW:        return "firmware";    
        case FM_FREE:      return "free";    
        case FM_PIC_DATA:  return "pic_00(BMP)";
        case FM_LOG_EMPTY: return "log(empty)";    
        case FM_LOG_DATA:  return "log(DATA)";      
        case FM_STORE:     return "flash_store";      
        default:           return "data?";    
    }    
}    

// LOGTEST [n] [step_min] — тестовые события в кольцевой журнал.      
//   LOGTEST 10      — 10 событий EV_SELFTEST_OK, epoch=now      
//   LOGTEST 40 2    — 40 событий, epoch=now+i*2мин (проверка сортировки/скана)      
// TXLOOP → LOGTEST 5 → TXSTOP — deferred-очередь во время передачи.      
static void cmd_logtest(const char* arg) {      
  int n = 1, step_min = 0;      
  if (arg && *arg) sscanf(arg, "%d %d", &n, &step_min);      
  if (n <= 0) n = 1;      
  if (n > 200) n = 200;   // защита от случайного "LOGTEST 99999"      
  if (step_min < 0) step_min = 0;      
      
  uint32_t ep0 = rtc_epoch();      
  uint32_t queued = 0, written = 0, failed = 0;      
  for (int i = 0; i < n; i++) {      
    bool ok = log_ring_append_ev_at(      
      EV_SELFTEST_OK, (uint8_t)(i & 0xFF),           // event + arg=номер      
      (uint32_t)i,                                    // aux — порядковый      
      ep0 + (uint32_t)i * (uint32_t)step_min * 60UL); // 0 → rtc_epoch() внутри      
    if (ok) {      
      if (rt.is_transmitting) queued++; else written++;      
    } else failed++;      
    if ((i & 0x1F) == 0x1F) delay(1);   // не душить loop на больших n      
  }      
  g_cmd_io->printf("LOGTEST: запрошено=%lu записано=%lu в_очередь=%lu ошибок=%lu\r\n",    
                (unsigned long)n, (unsigned long)written,    
                (unsigned long)queued, (unsigned long)failed);    
  g_cmd_io->printf("  кольцо: записей=%lu seq_next=%lu synth=%lu байт dropped=%lu\r\n",    
                (unsigned long)log_ring_count(),    
                (unsigned long)log_ring_seq_next(),    
                (unsigned long)log_ring_synth_len(),  
                (unsigned long)log_ring_dropped());    
}

static void cmd_fmap(void) {    
    const uint32_t FSZ  = PICO_FLASH_SIZE_BYTES;    
    const uint32_t SEC  = FLASH_SECTOR_SIZE;    
    const uint32_t NSEC = FSZ / SEC;    
    const uint8_t* base = (const uint8_t*)XIP_BASE;    
  
    g_cmd_io->printf("# fmap: flash=%lu KB sectors=%lu log=%06lx..%06lx store=%06lx..%06lx\n",    
                  (unsigned long)(FSZ / 1024), (unsigned long)NSEC,    
                  (unsigned long)FS_LOG_FLASH_OFF,    
                  (unsigned long)(FS_LOG_FLASH_OFF + FS_LOG_FLASH_LEN - 1),    
                  (unsigned long)(FSZ - FS_STORE_BYTES),    
                  (unsigned long)(FSZ - 1));    
  
    fmap_class_t run_cls = (fmap_class_t)-1;    
    uint32_t run_start = 0, fw_end = 0;    
  
    for (uint32_t s = 0; s <= NSEC; s++) {    
        fmap_class_t cls = FM_FREE;    
        if (s < NSEC) {    
            uint32_t off = s * SEC;    
            const uint32_t* w = (const uint32_t*)(base + off);    
            bool empty = true;    
            for (uint32_t i = 0; i < SEC / 4; i++)    
                if (w[i] != 0xFFFFFFFFu) { empty = false; break; }    
            cls = fmap_classify(off, empty);      
            if (cls == FM_FW) fw_end = off + SEC;   // прошивка — только до окна картинки
        }    
        if (s == NSEC || cls != run_cls) {    
            if (run_cls != (fmap_class_t)-1)    
                g_cmd_io->printf("# %06lx..%06lx  %4lu KB  %s\n",    
                              (unsigned long)run_start,    
                              (unsigned long)(s * SEC - 1),    
                              (unsigned long)((s * SEC - run_start) / 1024),    
                              fmap_name(run_cls));    
            run_cls = cls; run_start = s * SEC;    
        }    
        if ((s & 0x3F) == 0) g_cmd_io->flush();    
    }    
    g_cmd_io->printf("# fmap: firmware end ~0x%06lx, free before pic ~%lu KB\n",        
                  (unsigned long)fw_end,        
                  (unsigned long)((flash_pic_region_off() - fw_end) / 1024));
}

