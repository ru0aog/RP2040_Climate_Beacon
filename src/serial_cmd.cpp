// ============================================================================  
// serial_cmd.cpp — командный интерфейс по USB CDC  
// Команды (регистр не важен, Enter = '\n' или '\r'):  
//   HELP          — список команд  
//   STATS         — состояние автомата, RTC, VFO, датчиков, паспорт OCTEST
//   SCAN          — принудительный I2C-скан (board_init BI_FULL_SCAN)  
//   DEVICES       — дамп DEVICES.TBL    
//   DEVTABLE      — таблица устройств (слоты, пины, адреса)
//   FMAP          — карта Flash: firmware/free/log/store (RLE по секторам)
//   FMTEST        — диагностика RAM-диска и MSC (главное для текущей отладки)  
//   FMTABLE       — таблица файлов (кластеры, размеры)  
//   LOGDUMP       — содержимое LOG.TXT в порт  
//   CLIMATE       — статистика climate (min/max/avg, число замеров)  
//   CAL           — запуск DDS_CAL (разгон + паспорт)  
//   EXTREME       — запуск EXTREME-калибровки (только вручную!)  
//   TXTEST        — одна тестовая JTTY-передача вне расписания  
//   REBOOT        — перезагрузка  
//   WIPEDEV       — стереть DEVICES.TBL (следующий старт = первый)    
//   SETTIME       — установка RTC: SETTIME YYYY-MM-DD HH:MM:SS DOW      
//   TIME          — текущее время RTC
//   CARRIER       — несущая: CARRIER <clk 0..2> <freq_hz> | CARRIER OFF  
//   VHFTUNE       — сухой расчёт УКВ-несущей: VHFTUNE <freq_hz> (30..150 МГц)    
//   VHFNEAR       — исчерпывающий поиск ближайшей частоты: VHFNEAR <freq_hz> (144-146 МГц)  
//   VHFRAW        — ручная раскладка: VHFRAW <refdiv> <fbdiv> <p1> <p2> <div_q8> <pio_int> <pio_frac>
//   GPINIT        — пересадка clk_usb/adc/rtc на pll_sys=144 МГц (один раз)  
//   GPNEAR        — ближайшая частота GPOUT: GPNEAR <freq_hz>  
//   GPRAW         — ручная раскладка: GPRAW <pin> <refdiv> <fbdiv> <p1> <p2> <div_q8>  
//   GPOFF         — стоп и возврат клоков к boot-конфигурации    
//   DDSINIT       — вход в режим передачи: pll_sys=384 МГц, pll_usb свободен    
//   DDSNEAR       — ближайшая частота: DDSNEAR <freq_hz>    
//   DDSRAW        — ручная раскладка: DDSRAW <pin> <refdiv> <fbdiv> <p1> <p2> <div_q8>    
//   DDSGRID       — сетка тонов: DDSGRID <base_hz> <step_hz> <ntones>    
//   DDSOFF        — выход: pll_sys=133 МГц, vsel -> дефолт    
//   TXLOOP        — непрерывная JTTY-посылка до TXSTOP  
//   RTTYTX        — RTTY-45 посылка: RTTYTX <freq_hz> [INV] <текст>
//   RTTYLOOP      — RTTY-45 по кольцу: RTTYLOOP <freq_hz> [INV] <текст>
//   RSIDTX        — RSID-маркер: RSIDTX <freq_hz> <код>  
//   TXSTOP        — остановить передачу  
// ============================================================================  
  
#include "serial_cmd.h"
#include "config.h"
#include "diagnostics.h"
#include "beacon_state.h"
#include "board_init.h"
#include "rtc.h"
#include "climate.h"
#include "sensors.h"
#include "storage/file_manager.h"
#include "storage/flash_store.h"
#include "storage/config_parser.h"
#include "storage/log_ring.h"       // log_ring_synth, log_ring_synth_len, log_ring_count    
#include "storage/report_store.h"   // кольцо отчётов RPT_*    
#include "modes/mode_iface.h"      // MODE_RTTY/MODE_RSID  
#include "vfo/vfo.h"  
#include "vfo/si5351_driver.h"
#include "vfo/vfo_vhf.h"        // vfo_vhf_calc — сухой расчёт УКВ-несущей
#include "vfo/vhf_cw.h"         // циклическая CW-посылка на УКВ
#include "scheduler.h"          // TaskItem, scheduler_tasks, MAX_SCHEDULE_TASKS
#include "vfo/vfo_gpout.h"      // УКВ-несущая через PLL_USB + CLOCK_GPOUT
#include "vfo/vfo_dds.h"        // DDS-тонгенератор на PLL_USB + CLOCK_GPOUT
#include <hardware/flash.h>    
#include <pico/platform.h>   // XIP_BASE   
#include "tusb.h"   // tud_cdc_available, tud_cdc_read_char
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
extern char     g_tx_text[64];      // текст посылки для RTTY (главный файл)  
extern uint8_t  g_rsid_code;        // код RSID для RSIDTX (главный файл)    
  
static void cmd_fmap(void);         // определение в конце файла    
  
// ----------------------------------------------------------------------------    
// Приём строки    
// ----------------------------------------------------------------------------    
static char    s_line[96];  
static uint8_t s_len = 0;  
  
// ----------------------------------------------------------------------------  
// Команды  
// ----------------------------------------------------------------------------  
static void cmd_help() {
  Serial.println(F("--- Команды ---"));
  Serial.println(F("HELP STATS SCAN DEVICES DEVTABLE FMTEST FMAP FMTABLE LOGDUMP"));  
  Serial.println(F("LOGTEST [n] [t0_x10] [step_min] — тест-записи (40 -50 2 = мороз)"));
  Serial.println(F("REENUM      — пере-энумерация USB-диска (обновить LOG.TXT у хоста)"));
  Serial.println(F("REPORT [нач кон] [порогx10] [SAVE] — отчёт (ALL=всё, SAVE=в файл)"));    
  Serial.println(F("RPTLIST — список отчётов, RPTWIPE — стереть область отчётов"));    
  Serial.println(F("CLIMATE SCHED CAL EXTREME TXTEST REBOOT WIPEDEV"));
  Serial.println(F("SETTIME YYYY-MM-DD HH:MM:SS DOW — установка RTC (1=Пн..7=Вс)"));
  Serial.println(F("TIME — текущее время RTC"));
  Serial.println(F("CARRIER <clk> <freq_hz> | CARRIER OFF — тестовая несущая"));  
  Serial.println(F("VHFTUNE <freq_hz> — сухой расчёт УКВ-несущей 30..150 МГц"));      
  Serial.println(F("VHFNEAR <freq_hz> — ближайшая достижимая частота 144-146 МГц (сухой расчёт)"));      
  Serial.println(F("VHFRAW <refdiv> <fbdiv> <p1> <p2> <div_q8> <pio_int> <pio_frac> — ручная раскладка + запуск"));      
  Serial.println(F("VHFON <freq_hz> — несущая на pin_freq_out, VHFOFF — стоп"));      
  Serial.println(F("VHFCW <freq_hz> <wpm> <period_s> <текст> — циклическая CW, VHFCW OFF — стоп"));        
  Serial.println(F("GPINIT — пересадка clk_usb/adc/rtc на pll_sys=144 МГц, освобождение pll_usb"));        
  Serial.println(F("GPNEAR <freq_hz> — ближайшая частота GPOUT (сухой расчёт)"));        
  Serial.println(F("GPRAW <pin> <refdiv> <fbdiv> <p1> <p2> <div_q8> — ручная раскладка + запуск"));        
  Serial.println(F("GPOFF — стоп, возврат pll_usb/clk-доменов к boot-конфигурации"));          
  Serial.println(F("DDSINIT — вход в TX-режим: pll_sys=384 MHz, pll_usb free"));          
  Serial.println(F("DDSNEAR <freq_hz> — ближайшая частота DDS (сухой расчёт)"));          
  Serial.println(F("DDSRAW <pin> <refdiv> <fbdiv> <p1> <p2> <div_q8> — раскладка + запуск"));          
  Serial.println(F("DDSGRID <base_hz> <step_hz> <ntones> — сетка тонов (после DDSRAW)"));          
  Serial.println(F("DDSOFF — выход: pll_sys=133 MHz, vsel -> дефолт"));           
  Serial.println(F("TXLOOP [freq_hz] — непрерывная JTTY-посылка, TXSTOP — стоп"));    
  Serial.println(F("RTTYTX <freq_hz> [INV] <текст> — RTTY-45 посылка"));    
  Serial.println(F("RTTYLOOP <freq_hz> [INV] <текст> — RTTY-45 по кольцу до TXSTOP"));
  Serial.println(F("RSIDTX <freq_hz> <код> — RSID-маркер (RTTY-45 = 39)"));    
  Serial.println(F("TXTEST [freq_hz] — одна посылка (по умолч. 14.097 МГц)"));  
}  
  
static void cmd_status() {      
  Serial.printf("state=%d usb=%d rtc_valid=%d vfo=%d backend=%d sensors=%d tx=%d\r\n",      
    (int)rt.state, (int)rt.usb_connected, (int)rt.rtc_time_valid,      
    (int)rt.vfo_ready, (int)rt.active_backend,      
    (int)rt.sensors_ready, (int)rt.is_transmitting);      
  Serial.printf("uptime=%lu ms  heap_free~%u\r\n",    
    (unsigned long)millis(), (unsigned)rp2040.getFreeHeap());    
  
  // Аппаратный паспорт: результаты OCTEST (потолок разгона)  
  const HwPassport* pp = flash_store_passport();  
  if (pp) {  
    Serial.printf("Passport: clk_sys_max=%lu Hz pll_vco_max=%lu Hz xosc_corr=%ld ppb wd_resets=%lu boots=%lu\r\n",  
      (unsigned long)pp->clk_sys_max_hz,  
      (unsigned long)pp->pll_vco_max_hz,  
      (long)pp->xosc_corr_ppb,  
      (unsigned long)pp->watchdog_resets,  
      (unsigned long)pp->boot_count);  
  }
  Serial.printf("clk_sys=%lu clk_usb=%lu clk_rtc=%lu\r\n",  
      (unsigned long)clock_get_hz(clk_sys),  
      (unsigned long)clock_get_hz(clk_usb),  
      (unsigned long)clock_get_hz(clk_rtc));
uint32_t vsel = (vreg_and_chip_reset_hw->vreg & VREG_AND_CHIP_RESET_VREG_VSEL_BITS)  
                >> VREG_AND_CHIP_RESET_VREG_VSEL_LSB;  
Serial.printf("vsel=0x%02lx (~%lu mV)\r\n",  
    (unsigned long)vsel,  
    (unsigned long)(550 + 50 * vsel));   // 0x0b->1100, 0x0f->1300  

uint32_t baudr = ssi_hw->baudr & 0xFFu;   // SCKDV — биты [7:0]  
Serial.printf("clk_flash=%lu Hz (BAUDR=%lu)\r\n",  
    (unsigned long)(baudr ? clock_get_hz(clk_sys) / baudr : 0),  
    (unsigned long)baudr);
}    
  
static void cmd_fmtable() {  
  static const char* names[FM_COUNT] =  
    {"SET.TXT","TX.TXT","README.TXT","SHEM.GIF","DEVICES.TBL","LOG.TXT"};    
  for (uint8_t i = 0; i < FM_COUNT; i++) {  
    Serial.printf("%-12s size=%lu max=%lu\r\n", names[i],  
      (unsigned long)fm_file_size((FmFileId)i),  
      (unsigned long)fm_file_max_size((FmFileId)i));  
  }  
}  
  
// Диагностика MSC: почему хост не видит диск  
static void cmd_fmtest() {  
  Serial.println(F("--- FMTEST ---"));  
  Serial.printf("TinyUSB mounted=%d\r\n", (int)TinyUSBDevice.mounted());  
  Serial.printf("MSC ready=%d\r\n", (int)fm_is_ready());    
  // Контрольные байты образа: boot-сектор должен начинаться с EB xx 90  
  const uint8_t* d = fm_disk_image();  
  Serial.printf("boot[0..2]=%02X %02X %02X (ожид. EB xx 90)\r\n",  
    d[0], d[1], d[2]);  
  Serial.printf("FAT sig[510]=%02X%02X (ожид. 55AA)\r\n", d[510], d[511]);  
  cmd_fmtable();  
}  
  
static void cmd_logdump() {      
  Serial.printf("--- LOG.TXT (%lu байт, %lu записей) ---\r\n",      
    (unsigned long)log_ring_synth_len(), (unsigned long)log_ring_count());      
  uint8_t buf[512];      
  // synth_len читаем в условии цикла: если во время печати прошёл замер    
  // (ST_MEASURE → log_ring_append), новая запись допечатается, а не обрежется    
  for (uint32_t off = 0; off < log_ring_synth_len(); ) {      
    uint32_t got = log_ring_synth(off, buf, sizeof(buf));      
    if (!got) break;      
    Serial.write(buf, got);      
    off += got;      
  }      
  Serial.println();      
}      
  
static void cmd_climate() {  
  const ClimateStats* st = climate_stats();  
  Serial.printf("samples=%u valid=%d\r\n", climate_sample_count(), (int)st->valid);  
  if (st->valid) {    
    char tmin[12], tmax[12], tavg[12], pavg[12], havg[12];    
    dtostrf(st->t_min, 0, 1, tmin);    
    dtostrf(st->t_max, 0, 1, tmax);    
    dtostrf(st->t_avg, 0, 1, tavg);    
    dtostrf(st->p_avg, 0, 1, pavg);    
    dtostrf(st->h_avg, 0, 1, havg);    
    Serial.printf("Tmin=%s Tmax=%s Tavg=%s Pavg=%s Havg=%s\r\n",    
      tmin, tmax, tavg, pavg, havg);    
  }    
}  
  
static void cmd_devices() {  
  const uint8_t* t = board_devices_table();  
  uint32_t n = board_devices_table_len();  
  Serial.printf("--- DEVICES.TBL (%lu байт) ---\r\n", (unsigned long)n);  
  for (uint32_t i = 0; i < n; i++) {  
    Serial.printf("%02X ", t[i]);  
    if ((i & 15) == 15) Serial.println();  
  }  
  Serial.println();  
}

// Таблица устройств — как printDeviceTable() в RP2040_beacon  
static void cmd_devtable() {  
  const uint8_t* t = board_devices_table();   // 6 слотов по 5 байт  
  static const char* names[6] =  
    {"device_SI", "device_DS", "device_BM",  
     "device_AH", "device_AT", "device_DL"};  
  
  Serial.println(F("=========================================================================="));  
  Serial.println(F("  Устройство   PIN SDA   PIN SCL   Wire No   Address     Имя"));  
  Serial.println(F("--------------------------------------------------------------------------"));  
  
  char buf[96];  
  for (uint8_t i = 0; i < 6; i++) {  
    const uint8_t* d = t + i * 5;  
    if (d[0] == 0) continue;   // слот пуст — строку пропускаем  
    snprintf(buf, sizeof(buf),  
             "  %-10s    %2u        %2u        %u        0x%02X       %s",  
             names[i], d[2], d[3], d[1], d[4], names[i]);  
    Serial.println(buf);  
  }  
  Serial.println(F("=========================================================================="));  
}  

static void cmd_sched() {  
  const TaskItem* t = scheduler_tasks();  
  for (uint8_t i = 0; i < MAX_SCHEDULE_TASKS; i++) {  
    if (!t[i].active) continue;  
    Serial.printf("[%u] %02u:%02u freq=%lu mode=%u\r\n", i,  
      t[i].start_hour, t[i].start_min,  
      (unsigned long)t[i].freq_hz, (int)t[i].mode);  
  }  
  Serial.printf("next_start_min=%ld\r\n", (long)scheduler_next_start_minute());  
}  

// SETTIME YYYY-MM-DD HH:MM:SS DOW — установка времени RTC  
// DOW: 1=Пн ... 7=Вс. Пример: SETTIME 2026-12-06 12:00:00 7  
static void cmd_settime(const char* args) {  
  uint16_t y; uint8_t mo, d, h, mi, s, dow;  
  int n = sscanf(args, "%hu-%hhu-%hhu %hhu:%hhu:%hhu %hhu",  
                 &y, &mo, &d, &h, &mi, &s, &dow);  
  if (n != 7 || y < 2000 || y > 2099 || mo < 1 || mo > 12 ||  
      d < 1 || d > 31 || h > 23 || mi > 59 || s > 59 || dow < 1 || dow > 7) {  
    Serial.println(F("Формат: SETTIME YYYY-MM-DD HH:MM:SS DOW (1=Пн..7=Вс)"));  
    return;  
  }  
  // rtc_set_datetime сама сбрасывает OSF у DS3231 и ставит rt.rtc_time_valid    
  if (!rtc_set_datetime(y, mo, d, h, mi, s, dow)) {      
    Serial.println(F("SETTIME: ошибка записи в RTC"));      
    return;      
  }      
  // Readback — подтверждение реального содержимого регистров    
  uint16_t ry; uint8_t rmo, rd, rh, rmi, rs, rw;    
  if (rtc_get_datetime(&ry, &rmo, &rd, &rh, &rmi, &rs, &rw))    
    Serial.printf("OK: RTC %04u-%02u-%02u %02u:%02u:%02u dow=%u\n",    
                  ry, rmo, rd, rh, rmi, rs, rw);    
  else    
    Serial.println(F("SETTIME: записано, но readback не удался"));    
}    

// TIME — текущее время RTC  
static void cmd_time() {  
  uint16_t y; uint8_t mo, d, h, mi, s, w;  
  if (!rtc_get_datetime(&y, &mo, &d, &h, &mi, &s, &w)) {  
    Serial.println(F("RTC unavailable"));  
    return;  
  }  
  Serial.printf("%04u-%02u-%02u %02u:%02u:%02u dow=%u%s\n",  
                y, mo, d, h, mi, s, w,  
                rt.rtc_time_valid ? "" : " (INVALID)");  
}  

// CARRIER <clk> <freq_hz> — непрерывная несущая на CLK0..CLK2    
// CARRIER OFF — погасить все выходы    
// Пример: CARRIER 0 14097000    
static void cmd_carrier(const char* args) {    
  if (!strncasecmp(args, "OFF", 3)) {    
    for (uint8_t c = 0; c < 3; c++) si5351_carrier(c, 0, false);    
    Serial.println(F("CARRIER off"));    
    return;    
  }    
  unsigned clk; unsigned long freq;      
  if (sscanf(args, "%u %lu", &clk, &freq) != 2 || clk > 2 ||      
      freq < 8000UL || freq > 225000000UL) {      
    Serial.println(F("Формат: CARRIER <clk 0..2> <freq_hz> | CARRIER OFF"));    
    return;    
  }    
  if (rt.active_backend != VFO_BACKEND_SI5351) {    
    Serial.println(F("CARRIER: backend != Si5351"));    
    return;    
  }    
  if (!si5351_carrier((uint8_t)clk, (uint64_t)freq * 1000ULL, true)) {    
    Serial.println(F("CARRIER: ошибка установки"));    
    return;    
  }    
  Serial.printf("CARRIER on: CLK%u %lu Hz\n", clk, freq);    
}    

// TXLOOP [freq_hz] — непрерывная JTTY-посылка до TXSTOP      
static void cmd_txloop(const char* args) {        
  if (rt.state != ST_IDLE) {        
    Serial.println(F("TXLOOP: автомат занят"));        
    return;        
  }        
  unsigned long f = 0;    
  sscanf(args, "%lu", &f);    
  if (f && (f < 8000UL || f > 146000000UL)) {    
    Serial.println(F("TXLOOP: freq вне 8 кГц..146 МГц (предел JTTY-сетки)"));    
    return;    
  }    
  g_tx_freq_override = (uint32_t)f;    
  txloop_set(true);        
  Serial.printf("TX: loop -> ST_TX_PREPARE f=%lu Hz (TXSTOP для остановки)\n",    
                f ? f : 14097000UL);    
  beacon_set_state(ST_TX_PREPARE);        
}        
    
// TXSTOP — остановить передачу (и снять loop-флаг)    
static void cmd_txstop() {      
  txloop_set(false);      
  beacon_request_tx_stop(TX_STOP_CMD);      
  Serial.println(F("TX: stop requested"));      
}      

// RTTYTX <freq_hz> [INV] <текст> — одна RTTY-45 посылка (45.45 бод, 170 Гц)  
// freq_hz = средняя частота между mark и space. INV — инверсия mark/space.  
// Пример: RTTYTX 14097000 TEST RU0AOG  
static void cmd_rttytx(const char* args) {  
  if (rt.state != ST_IDLE) {  
    Serial.println(F("RTTYTX: автомат занят"));  
    return;  
  }  
  unsigned long f = 0;  
  int n = sscanf(args, "%lu", &f);  
  if (n != 1 || f < 8000UL || f > 146000000UL) {  
    Serial.println(F("Формат: RTTYTX <freq_hz> [INV] <текст>"));  
    return;  
  }  
  // пропускаем число и пробелы  
  while (*args && *args != ' ') args++;  
  while (*args == ' ') args++;  
  bool inv = false;  
  if (!strncasecmp(args, "INV ", 4)) { inv = true; args += 4; }  
  if (!*args) {  
    Serial.println(F("RTTYTX: пустой текст"));  
    return;  
  }  
  strncpy(g_tx_text, args, sizeof(g_tx_text) - 1);  
  g_tx_text[sizeof(g_tx_text) - 1] = 0;  
  g_rtty_invert = inv;  
  g_tx_freq_override = (uint32_t)f;  
  g_tx_mode_override = MODE_RTTY;  
  Serial.printf("TX: RTTY -> ST_TX_PREPARE f=%lu Hz inv=%d text='%s'\n",  
                f, (int)inv, g_tx_text);  
  beacon_set_state(ST_TX_PREPARE);  
}  

// RTTYLOOP <freq_hz> [INV] <текст> — RTTY-45 по кольцу до TXSTOP    
// Тот же парсинг, что у RTTYTX, плюс txloop_set(true).    
static void cmd_rttyloop(const char* args) {    
  if (rt.state != ST_IDLE) {    
    Serial.println(F("RTTYLOOP: автомат занят"));    
    return;    
  }    
  unsigned long f = 0;    
  int n = sscanf(args, "%lu", &f);    
  if (n != 1 || f < 8000UL || f > 146000000UL) {    
    Serial.println(F("Формат: RTTYLOOP <freq_hz> [INV] <текст>"));    
    return;    
  }    
  // пропускаем число и пробелы    
  while (*args && *args != ' ') args++;    
  while (*args == ' ') args++;    
  bool inv = false;    
  if (!strncasecmp(args, "INV ", 4)) { inv = true; args += 4; }    
  if (!*args) {    
    Serial.println(F("RTTYLOOP: пустой текст"));    
    return;    
  }    
  strncpy(g_tx_text, args, sizeof(g_tx_text) - 1);    
  g_tx_text[sizeof(g_tx_text) - 1] = 0;    
  g_rtty_invert = inv;    
  g_tx_freq_override = (uint32_t)f;    
  g_tx_mode_override = MODE_RTTY;    
  txloop_set(true);    
  Serial.printf("TX: RTTY loop -> ST_TX_PREPARE f=%lu Hz inv=%d text='%s' (TXSTOP для остановки)\n",    
                f, (int)inv, g_tx_text);    
  beacon_set_state(ST_TX_PREPARE);    
}    

// RSIDTX <freq_hz> <код> — одиночный RSID-маркер (16 тонов MFSK)  
// Пример: RSIDTX 14097000 39  
static void cmd_rsidtx(const char* args) {  
  if (rt.state != ST_IDLE) {  
    Serial.println(F("RSIDTX: автомат занят"));  
    return;  
  }  
  unsigned long f = 0; unsigned code = 0;  
  if (sscanf(args, "%lu %u", &f, &code) != 2 ||  
      f < 8000UL || f > 146000000UL || code > 511) {  
    Serial.println(F("Формат: RSIDTX <freq_hz> <код 0..511>"));  
    return;  
  }  
  g_rsid_code = (uint8_t)code;  
  g_tx_freq_override = (uint32_t)f;  
  g_tx_mode_override = MODE_RSID;  
  Serial.printf("TX: RSID -> ST_TX_PREPARE f=%lu Hz code=%u\n", f, code);  
  beacon_set_state(ST_TX_PREPARE);  
}  

// ----------------------------------------------------------------------------  
// Диспетчер  
// ----------------------------------------------------------------------------  

static void emit_ser(const char* s) { Serial.print(s); }      
      
// Буфер для материализации отчёта (SAVE): emit пишет и в Serial, и в буфер    
static char    s_rpt_buf[RPT_TEXT_MAX];    
static uint32_t s_rpt_len;    
static void emit_ser_buf(const char* s) {    
  Serial.print(s);    
  uint32_t n = strlen(s);    
  if (s_rpt_len + n < sizeof(s_rpt_buf)) {    
    memcpy(s_rpt_buf + s_rpt_len, s, n);    
    s_rpt_len += n;    
    s_rpt_buf[s_rpt_len] = 0;    
  }    
}    
    
// Имя отчёта "MM-DD_TT.TXT": TT = "AA" (авто) или "00".."99" (ручной за сутки).    
// Ручной номер — max(NN среди сегодняшних)+1, чтобы пережить ребут.    
// name — буфер минимум 13 байт: 12 символов имени + NUL для snprintf.  
// В report_store уйдут ровно первые 12 байт (без NUL).  
static void rpt_make_name(char name[13], bool auto_rpt) {      
  char d[12], t[10];      
  log_ring_epoch_to_dt(rtc_epoch(), d, t);   // "YYYY-MM-DD", "HH:MM:SS"      
  if (auto_rpt) {      
    snprintf(name, 13, "%c%c-%c%c_AA.TXT", d[5], d[6], d[8], d[9]);      
    return;      
  }      
  // ищем max NN среди отчётов этого дня      
  int max_nn = -1;      
  char nm[12]; uint32_t ep; const uint8_t* tx; uint32_t ln;      
  for (uint8_t k = 0; report_store_get(k, nm, &ep, &tx, &ln); k++) {      
    if (nm[0] == d[5] && nm[1] == d[6] && nm[3] == d[8] && nm[4] == d[9] &&      
        nm[6] >= '0' && nm[6] <= '9' && nm[7] >= '0' && nm[7] <= '9') {      
      int nn = (nm[6] - '0') * 10 + (nm[7] - '0');      
      if (nn > max_nn) max_nn = nn;      
    }      
  }      
  if (max_nn >= 99) { name[0] = 0; return; }   // лимит ручных за сутки      
  snprintf(name, 13, "%c%c-%c%c_%02d.TXT", d[5], d[6], d[8], d[9], max_nn + 1);      
}      
    
// Общая генерация+сохранение: вызывается из REPORT SAVE и авто-триггера    
bool report_generate_save(uint32_t t0, uint32_t t1, int16_t thr, bool auto_rpt) {      
  char name[13];      
  rpt_make_name(name, auto_rpt);      
  if (!name[0]) { Serial.println(F("REPORT SAVE: лимит 99 ручных отчётов/сутки")); return false; }      
  s_rpt_len = 0;      
  log_ring_report(t0, t1, thr, emit_ser_buf);      
  if (!report_store_append(name, (const uint8_t*)s_rpt_buf, s_rpt_len)) {      
    Serial.println(F("REPORT SAVE: ошибка записи во flash"));      
    return false;      
  }      
  Serial.print(F("REPORT SAVE: ")); Serial.write(name, 12);   // имя без NUL    
  Serial.printf(" (%lu байт)\r\n", (unsigned long)s_rpt_len);      
  return true;      
}      
      
// REPORT [YYYY-MM-DD HH:MM YYYY-MM-DD HH:MM] [порогx10] [SAVE] | ALL [SAVE]      
static void cmd_report(const char* arg) {      
  while (arg && *arg == ' ') arg++;   // срезать пробел после REPORT      
  bool save = false;    
  // SAVE — последнее слово (регистр уже верхний)    
  uint32_t alen = arg ? strlen(arg) : 0;    
  if (alen >= 4 && strcmp(arg + alen - 4, "SAVE") == 0) {    
    save = true;    
    alen -= 4;    
    while (alen && arg[alen-1] == ' ') alen--;    
  }    
  uint32_t t1 = rtc_epoch(), t0 = t1 - 86400;        
  int16_t thr = 0;        
  int y,mo,d,h,mi, y2,mo2,d2,h2,mi2;        
  int thr_x10 = 0;   // порог в десятых °C: 300 = 30.0, -50 = -5.0      
                    // (%f в sscanf не слинкован на этой коре — только целые)      
  if (!arg || !*arg || !alen) { /* дефолт 24ч */ }        
  else if (strncmp(arg, "ALL", 3) == 0) { t0 = 0; t1 = UINT32_MAX; }        
  else if (sscanf(arg, "%d-%d-%d %d:%d %d-%d-%d %d:%d %d",        
                  &y,&mo,&d,&h,&mi, &y2,&mo2,&d2,&h2,&mi2, &thr_x10) >= 10) {        
    t0 = lr_dt_to_epoch_pub(y,mo,d,h,mi,0);        
    t1 = lr_dt_to_epoch_pub(y2,mo2,d2,h2,mi2,0);        
    thr = (int16_t)thr_x10;        
  } else {        
    Serial.println(F("REPORT [YYYY-MM-DD HH:MM YYYY-MM-DD HH:MM] [порогx10] [SAVE] | ALL"));        
    return;        
  }        
  if (save) report_generate_save(t0, t1, thr, false);    
  else      log_ring_report(t0, t1, thr, emit_ser);        
}        
    
// RPTLIST — список сохранённых отчётов    
static void cmd_rptlist() {    
  uint8_t n = report_store_count();    
  Serial.printf("--- Отчёты: %u шт ---\r\n", n);    
  char nm[12]; uint32_t ep; const uint8_t* tx; uint32_t ln;    
  for (uint8_t k = 0; k < n; k++) {    
    if (!report_store_get(k, nm, &ep, &tx, &ln)) break;    
    char d[12], t[10];    
    log_ring_epoch_to_dt(ep, d, t);    
    Serial.print("  "); Serial.write(nm, 12);  
    Serial.printf(" %s %s  %lu байт\r\n", d, t, (unsigned long)ln);      
  }    
}    

static void cmd_logtest(const char* arg);   // определена ниже   
  
// VHFTUNE <freq_hz> — сухой расчёт УКВ-несущей (30..150 МГц, CW).  
// Только математика: clk_sys/pio_int/frac/step/err — ВЧ не включается.  
// Пример: VHFTUNE 144500000  
static void cmd_vhftune(const char* arg) {  
  unsigned long f = 0;  
  if (sscanf(arg, "%lu", &f) != 1 ||  
      f < VHF_FREQ_MIN_HZ || f > VHF_FREQ_MAX_HZ) {  
    Serial.printf("Формат: VHFTUNE <freq_hz %lu..%lu>\r\n",  
                  (unsigned long)VHF_FREQ_MIN_HZ,  
                  (unsigned long)VHF_FREQ_MAX_HZ);  
    return;  
  }  
  VhfPlan p = vfo_vhf_calc((uint32_t)f);  
  if (!p.valid) {  
    Serial.println(F("VHFTUNE: нет решения (clk_sys вне диапазона)"));  
    return;  
  }  
  Serial.printf("f=%lu Hz -> clk_sys=%lu Hz (fbdiv=%lu p1=%lu p2=%lu vsel=%lu oc=%lu)\r\n",  
                f,  
                (unsigned long)p.pll.clk_sys_hz,  
                (unsigned long)p.pll.fbdiv,  
                (unsigned long)p.pll.p1,  
                (unsigned long)p.pll.p2,  
                (unsigned long)p.pll.vsel,  
                (unsigned long)p.pll.is_oc);  
  Serial.printf("  pio_int=%lu frac=%lu dds_step=0x%08lX metric=%lu %s\r\n",  
                (unsigned long)p.tone.pio_int,  
                (unsigned long)p.tone.pio_frac,  
                (unsigned long)p.tone.dds_step,  
                (unsigned long)p.pll.metric,  
                p.clean ? "CLEAN" : "dither");  
  // фактическая частота после квантования делителя  
  Serial.printf("  snap=%lu Hz err=%+ld Hz%s\r\n",      
                (unsigned long)p.snap_hz,      
                (long)p.err_mhz,      
                (p.snap_hz != f) ? "  <- притяжка" : "");        
}    
    
// VHFON <freq_hz> — реальная несущая на pin_freq_out (30..150 МГц, CW).    
// Включает boost clk_sys + PIO; несущая сразу ВКЛ (key=true).    
// VHFOFF — погасить и вернуть clk_sys на номинал.    
// Пример: VHFON 144500000    
static void cmd_vhfon(const char* arg) {    
  unsigned long f = 0;    
  if (sscanf(arg, "%lu", &f) != 1 ||    
      f < VHF_FREQ_MIN_HZ || f > VHF_FREQ_MAX_HZ) {    
    Serial.printf("Формат: VHFON <freq_hz %lu..%lu>\r\n",    
                  (unsigned long)VHF_FREQ_MIN_HZ,    
                  (unsigned long)VHF_FREQ_MAX_HZ);    
    return;    
  }    
  if (vfo_vhf_running()) {    
    Serial.println(F("VHFON: уже работает — сначала VHFOFF"));    
    return;    
  }    
  if (!vfo_vhf_tune(hw_cfg.pin_freq_out, (uint32_t)f)) {    
    Serial.println(F("VHFON: нет решения (clk_sys вне диапазона)"));    
    return;    
  }    
  vfo_vhf_key(true);   // пин излучает    
  Serial.printf("VHF on: pin=%u f=%lu Hz f_act=%ld Hz (VHFOFF для остановки)\r\n",    
                (unsigned)hw_cfg.pin_freq_out, f,    
                (long)vfo_vhf_carrier_hz());    
}    
    
static void cmd_vhfoff() {      
  vfo_vhf_off();      
  Serial.println(F("VHF off: clk_sys -> номинал"));      
}      
      
// VHFCW <freq_hz> <wpm> <period_s> <текст> — циклическая CW-посылка.      
// VHFCW OFF — стоп и clk_sys на номинал.      
// Пример: VHFCW 144500000 15 10 RU0AOG TEST      
static void cmd_vhfcw(const char* arg) {      
  if (!strncasecmp(arg, "OFF", 3)) {      
    vhf_cw_stop();      
    Serial.println(F("VHFCW off"));      
    return;      
  }      
  unsigned long f = 0; unsigned wpm = 0, period = 0;      
  int n = sscanf(arg, "%lu %u %u", &f, &wpm, &period);      
  if (n != 3 || f < VHF_FREQ_MIN_HZ || f > VHF_FREQ_MAX_HZ ||      
      wpm < 5 || wpm > 60 || period < 2 || period > 3600) {      
    Serial.println(F("Формат: VHFCW <freq_hz> <wpm 5..60> <period_s 2..3600> <текст> | VHFCW OFF"));      
    return;      
  }      
  // текст — после третьего числа      
  for (uint8_t i = 0; i < 3 && *arg; i++) {      
    while (*arg && *arg != ' ') arg++;      
    while (*arg == ' ') arg++;      
  }      
  if (!*arg) {      
    Serial.println(F("VHFCW: пустой текст"));      
    return;      
  }      
  if (vhf_cw_active()) {      
    Serial.println(F("VHFCW: уже работает — сначала VHFCW OFF"));      
    return;      
  }      
  if (!vhf_cw_start(hw_cfg.pin_freq_out, (uint32_t)f, arg,      
                    (uint8_t)wpm, (uint16_t)period)) {      
    Serial.println(F("VHFCW: нет решения (clk_sys вне диапазона)"));      
    return;      
  }      
  Serial.printf("VHFCW on: pin=%u f=%lu Hz %u wpm period=%u s text='%s'\r\n",      
                (unsigned)hw_cfg.pin_freq_out, f, wpm, period, arg);      
}

// VHFNEAR <freq_hz> — исчерпывающий поиск ближайшей достижимой частоты.  
// Сухой расчёт: ВЧ не включается. Вывод — строкой, готовой для VHFRAW.  
// Пример: VHFNEAR 144500000  
static void cmd_vhfnear(const char* arg) {  
  unsigned long f = 0;  
  if (sscanf(arg, "%lu", &f) != 1 || f < 144000000UL || f > 146000000UL) {  
    Serial.println(F("Формат: VHFNEAR <freq_hz 144000000..146000000>"));  
    return;  
  }  
  VhfPlan p = vfo_vhf_find_nearest((uint32_t)f, vhf_effective_clk_max());  
  if (!p.valid) {  
    Serial.println(F("VHFNEAR: нет решения"));  
    return;  
  }  
  Serial.printf("f=%lu -> pll_out: refdiv=%lu fbdiv=%lu p1=%lu p2=%lu\r\n",  
                f,  
                (unsigned long)p.pll.refdiv,  
                (unsigned long)p.pll.fbdiv,  
                (unsigned long)p.pll.p1,  
                (unsigned long)p.pll.p2);  
  Serial.printf("  div_q8=%lu clk_eff=%lu Hz pio=%lu+%lu/256\r\n",  
                (unsigned long)p.pll.clk_sys_div_q8,  
                (unsigned long)p.pll.clk_sys_hz,  
                (unsigned long)p.tone.pio_int,  
                (unsigned long)p.tone.pio_frac);  
  Serial.printf("  f_act=%lu Hz err=%+ld Hz %s\r\n",  
                (unsigned long)lrint(p.tone.actual_hz),  
                (long)p.err_mhz,  
                p.clean ? "CLEAN" : "");  
  // Строка для copy-paste в VHFRAW  
  Serial.printf("  VHFRAW %lu %lu %lu %lu %lu %lu %lu\r\n",  
                (unsigned long)p.pll.refdiv,  
                (unsigned long)p.pll.fbdiv,  
                (unsigned long)p.pll.p1,  
                (unsigned long)p.pll.p2,  
                (unsigned long)p.pll.clk_sys_div_q8,  
                (unsigned long)p.tone.pio_int,  
                (unsigned long)p.tone.pio_frac);  
}  
  
// VHFRAW <refdiv> <fbdiv> <p1> <p2> <div_q8> <pio_int> <pio_frac> —  
// ручная раскладка всех ступеней + запуск генерации. Параметры применяются  
// как есть, без пересчёта — воспроизводит результат VHFNEAR.  
// Пример: VHFRAW 1 100 6 2 256 1 0  
static void cmd_vhfraw(const char* arg) {  
  unsigned long rd = 0, fb = 0, p1 = 0, p2 = 0, dq8 = 0, pi = 0, pf = 0;  
  if (sscanf(arg, "%lu %lu %lu %lu %lu %lu %lu",  
             &rd, &fb, &p1, &p2, &dq8, &pi, &pf) != 7) {  
    Serial.println(F("Формат: VHFRAW <refdiv> <fbdiv> <p1> <p2> <div_q8> <pio_int> <pio_frac>"));  
    return;  
  }  
  if (vfo_vhf_running()) {  
    Serial.println(F("VHFRAW: уже работает — сначала VHFOFF"));  
    return;  
  }  
  VhfPllConfig pll; memset(&pll, 0, sizeof(pll));  
  pll.refdiv = rd; pll.fbdiv = fb; pll.p1 = p1; pll.p2 = p2;  
  pll.clk_sys_div_q8 = dq8;  
  VhfToneParams tone; memset(&tone, 0, sizeof(tone));  
  tone.pio_int = pi; tone.pio_frac = pf;  
  if (!vfo_vhf_tune_raw(hw_cfg.pin_freq_out, &pll, &tone)) {  
    Serial.println(F("VHFRAW: параметры вне допустимых диапазонов"));  
    return;  
  }  
  vfo_vhf_key(true);  
  Serial.printf("VHF raw on: pin=%u f_act=%ld Hz (VHFOFF для остановки)\r\n",  
                (unsigned)hw_cfg.pin_freq_out,  
                (long)vfo_vhf_carrier_hz());  
}  

// GPINIT — одноразовая пересадка: pll_sys=144 МГц, clk_usb/adc/rtc на pll_sys,  
// pll_usb освобождается под ВЧ-генератор. Без разгона ядра.  
static void cmd_gpinit() {  
  if (vfo_gp_running()) {  
    Serial.println(F("GPINIT: GPOUT уже работает — сначала GPOFF"));  
    return;  
  }  
  if (!vfo_gp_init()) {  
    Serial.println(F("GPINIT: ошибка пересадки клоков"));  
    return;  
  }  
  Serial.println(F("GP init: pll_sys=144 MHz, clk_usb/adc/rtc <- pll_sys, pll_usb free"));  
}  
  
// GPNEAR <freq_hz> — поиск ближайшей достижимой частоты на GPOUT.  
// Сухой расчёт: ВЧ не включается. Вывод — строкой, готовой для GPRAW.  
static void cmd_gpnear(const char* arg) {  
  unsigned long f = 0;  
  if (sscanf(arg, "%lu", &f) != 1 || f < 30000000UL || f > 150000000UL) {  
    Serial.println(F("Формат: GPNEAR <freq_hz 30000000..150000000>"));  
    return;  
  }  
  GpPlan p = vfo_gp_find_nearest((uint32_t)f);  
  if (!p.valid) {  
    Serial.println(F("GPNEAR: нет решения"));  
    return;  
  }  
    // VCO считаем из pll: vco = xosc * fbdiv / refdiv  
    uint32_t xosc = vhf_calibrated_xosc_hz();  
    uint32_t vco_hz = (uint32_t)((uint64_t)xosc * p.pll.fbdiv /  
                                 (p.pll.refdiv ? p.pll.refdiv : 1));  
    Serial.printf("f=%lu -> pll_usb: refdiv=%lu fbdiv=%lu p1=%lu p2=%lu VCO=%lu MHz\r\n",  
                  f,  
                  (unsigned long)p.pll.refdiv,  
                  (unsigned long)p.pll.fbdiv,  
                  (unsigned long)p.pll.p1,  
                  (unsigned long)p.pll.p2,  
                  (unsigned long)(vco_hz / 1000000UL));  
    Serial.printf("  gpout_div=%lu.%02lu f_act=%lu Hz err=%+ld Hz %s\r\n",    
                  (unsigned long)(p.pll.gpout_div_q8 >> 8),    
                  (unsigned long)((p.pll.gpout_div_q8 & 0xFF) * 100 / 256),    
                  (unsigned long)p.f_act_hz,    
                  (long)p.err_hz,    
                  p.clean ? "CLEAN" : "");    
    Serial.printf("  GPRAW %u %lu %lu %lu %lu %lu\r\n",    
                  21u,                                  // GP21 = GPOUT0; смените при другом пине    
                  (unsigned long)p.pll.refdiv,    
                  (unsigned long)p.pll.fbdiv,    
                  (unsigned long)p.pll.p1,    
                  (unsigned long)p.pll.p2,    
                  (unsigned long)p.pll.gpout_div_q8);    
}  
  
// GPRAW <pin> <refdiv> <fbdiv> <p1> <p2> <div_q8> — ручная раскладка + запуск.  
// pin: 21/23/24/25 (GPOUT0..3). div_q8: 24.8, 256 = ÷1.  
static void cmd_gpraw(const char* arg) {  
  unsigned long pin = 0, rd = 0, fb = 0, p1 = 0, p2 = 0, dq8 = 0;  
  if (sscanf(arg, "%lu %lu %lu %lu %lu %lu",  
             &pin, &rd, &fb, &p1, &p2, &dq8) != 6) {  
    Serial.println(F("Формат: GPRAW <pin 21/23/24/25> <refdiv> <fbdiv> <p1> <p2> <div_q8>"));  
    return;  
  }  
  if (vfo_gp_running()) {    
    Serial.println(F("GPRAW: уже работает — сначала GPOFF"));    
    return;    
  }    
  if (!vfo_gp_inited()) {    
    Serial.println(F("GPRAW: сначала GPINIT — иначе pll_usb перестраивается под clk_usb"));    
    return;    
  }    
  GpPllConfig pll; memset(&pll, 0, sizeof(pll));    
  pll.refdiv = rd; pll.fbdiv = fb; pll.p1 = p1; pll.p2 = p2;    
  pll.gpout_div_q8 = (uint32_t)dq8;    
  if (!vfo_gp_tune_raw((uint8_t)pin, &pll)) {    
    Serial.println(F("GPRAW: параметры вне допустимых диапазонов (GPINIT выполнен?)"));  
    return;  
  }  
  Serial.printf("GP raw on: pin=%lu f_act=%ld Hz (GPOFF для остановки)\r\n",  
                pin, (long)vfo_gp_carrier_hz());  
}  
  
static void cmd_gpoff() {  
  vfo_gp_off();  
  Serial.println(F("GP off: pll_usb/clk-домены -> boot-конфигурация"));  
}  

// DDSINIT — вход в режим передачи: pll_sys=384 МГц (vsel=1.30 В),  
// clk_usb=48 МГц от pll_sys, pll_usb свободен под ВЧ-синтез.  
static void cmd_ddsinit() {  
  if (vfo_dds_running()) {  
    Serial.println(F("DDSINIT: DDS уже работает — сначала DDSOFF"));  
    return;  
  }  
  if (!vfo_dds_enter()) {  
    Serial.println(F("DDSINIT: ошибка пересадки клоков"));  
    return;  
  }  
  Serial.println(F("DDS init: pll_sys=384 MHz, clk_usb/adc/rtc <- pll_sys, pll_usb free"));  
}  
  
// DDSNEAR <freq_hz> — поиск ближайшей раскладки. Сухой расчёт, ВЧ не включается.  
static void cmd_ddsnear(const char* arg) {  
  unsigned long f = 0;  
  if (sscanf(arg, "%lu", &f) != 1 || f < 1000UL || f > 200000000UL) {  
    Serial.println(F("Формат: DDSNEAR <freq_hz 1000..200000000>"));  
    return;  
  }  
  DdsPlan p = vfo_dds_find_nearest((uint32_t)f);  
  if (!p.valid) {  
    Serial.println(F("DDSNEAR: нет решения"));  
    return;  
  }  
  uint32_t xosc = vhf_calibrated_xosc_hz();  
  uint32_t vco_hz = (uint32_t)((uint64_t)xosc * p.pll.fbdiv /  
                               (p.pll.refdiv ? p.pll.refdiv : 1));  
  Serial.printf("f=%lu -> pll_usb: refdiv=%lu fbdiv=%lu p1=%lu p2=%lu VCO=%lu MHz\r\n",  
                f,  
                (unsigned long)p.pll.refdiv,  
                (unsigned long)p.pll.fbdiv,  
                (unsigned long)p.pll.p1,  
                (unsigned long)p.pll.p2,  
                (unsigned long)(vco_hz / 1000000UL));  
  Serial.printf("  gpout_div=%lu.%02lu f_act=%lu Hz err=%+ld Hz %s\r\n",  
                (unsigned long)(p.pll.gpout_div_q8 >> 8),  
                (unsigned long)((p.pll.gpout_div_q8 & 0xFF) * 100 / 256),  
                (unsigned long)p.f_act_hz,  
                (long)p.err_hz,  
                p.clean ? "CLEAN" : "");  
  Serial.printf("  DDSRAW %u %lu %lu %lu %lu %lu\r\n",  
                21u,  
                (unsigned long)p.pll.refdiv,  
                (unsigned long)p.pll.fbdiv,  
                (unsigned long)p.pll.p1,  
                (unsigned long)p.pll.p2,  
                (unsigned long)p.pll.gpout_div_q8);  
}  
  
// DDSRAW <pin> <refdiv> <fbdiv> <p1> <p2> <div_q8> — раскладка + запуск несущей.  
static void cmd_ddsraw(const char* arg) {  
  unsigned long pin = 0, rd = 0, fb = 0, p1 = 0, p2 = 0, dq8 = 0;  
  if (sscanf(arg, "%lu %lu %lu %lu %lu %lu",  
             &pin, &rd, &fb, &p1, &p2, &dq8) != 6) {  
    Serial.println(F("Формат: DDSRAW <pin 21/23/24/25> <refdiv> <fbdiv> <p1> <p2> <div_q8>"));  
    return;  
  }  
  if (vfo_dds_running()) {  
    Serial.println(F("DDSRAW: уже работает — сначала DDSOFF"));  
    return;  
  }  
  if (!vfo_dds_inited()) {  
    Serial.println(F("DDSRAW: сначала DDSINIT — иначе pll_usb занят clk_usb"));  
    return;  
  }  
  DdsPllConfig pll; memset(&pll, 0, sizeof(pll));  
  pll.refdiv = rd; pll.fbdiv = fb; pll.p1 = p1; pll.p2 = p2;  
  pll.gpout_div_q8 = (uint32_t)dq8;  
  if (!vfo_dds_tune_raw((uint8_t)pin, &pll)) {  
    Serial.println(F("DDSRAW: параметры вне допустимых диапазонов (DDSINIT выполнен?)"));  
    return;  
  }  
  Serial.printf("DDS raw on: pin=%lu f_act=%ld Hz (DDSOFF для остановки)\r\n",  
                pin, (long)vfo_dds_carrier_hz());  
}  
  
// DDSGRID <base_hz> <step_hz> <ntones> — сетка тонов поверх текущей раскладки.  
// Требует DDSRAW: pll_out берётся из активной конфигурации.  
static void cmd_ddsgrid(const char* arg) {  
  unsigned long base = 0; double step = 0; unsigned long nt = 0;  
  // %lf в sscanf может быть не слинкован — step парсим как целое в мГц  
  long step_mhz = 0;  
  int n = sscanf(arg, "%lu %ld %lu", &base, &step_mhz, &nt);  
  if (n != 3 || !base || nt < 1 || nt > DDS_MAX_TONES) {  
    Serial.println(F("Формат: DDSGRID <base_hz> <step_mHz> <ntones 1..64>"));  
    return;  
  }  
  step = (double)step_mhz / 1000.0;  
  if (!vfo_dds_running()) {  
    Serial.println(F("DDSGRID: сначала DDSRAW — нужна активная раскладка pll_usb"));  
    return;  
  }  
  if (!vfo_dds_grid((uint32_t)base, step, (uint8_t)nt)) {  
    Serial.println(F("DDSGRID: тон вне диапазона делителя"));  
    return;  
  }  
  Serial.printf("DDS grid: base=%lu Hz step=%ld mHz n=%lu (set_tone через тест)\r\n",  
                base, step_mhz, nt);  
}  
  
static void cmd_ddsoff() {  
  vfo_dds_exit();  
  Serial.println(F("DDS off: pll_sys -> 133 MHz, vsel -> default, домены -> boot"));  
}  

static void serial_cmd_exec(char* cmd) {        
  // обрезка пробелов, верхний регистр  
  while (*cmd == ' ') cmd++;  
  for (char* p = cmd; *p; p++) *p = toupper(*p);  
  if (!*cmd) return;  
  
  if      (!strcmp(cmd, "HELP"))    cmd_help();  
  else if (!strcmp(cmd, "STATS"))  cmd_status();  
  else if (!strcmp(cmd, "SCAN"))    { board_init(BI_FULL_SCAN); cmd_devtable(); }    
  else if (!strcmp(cmd, "DEVTABLE")) cmd_devtable();    
  else if (!strcmp(cmd, "DEVICES")) cmd_devices();  
  else if (!strcmp(cmd, "FMTEST"))  cmd_fmtest();
  else if (!strcmp(cmd, "REENUM")) {fm_request_reenum();    
    Serial.println(F("re-enum запрошен: диск отключится и подключится заново,"    
                     " COM-порт упадёт на ~1 с"));}
  else if (!strcmp(cmd, "FMAP"))    cmd_fmap();
  else if (!strcmp(cmd, "FMTABLE")) cmd_fmtable();  
  else if (!strcmp(cmd, "LOGDUMP")) cmd_logdump();
  else if (strncmp(cmd, "REPORT", 6) == 0) cmd_report(cmd + 6);    
  else if (!strcmp(cmd, "RPTLIST")) cmd_rptlist();    
  else if (!strcmp(cmd, "RPTWIPE")) { report_store_wipe();    
                                      Serial.println(F("область отчётов стёрта")); }    
  else if (!strncmp(cmd, "LOGTEST", 7)) {    
            const char* a = cmd + 7;    
            while (*a == ' ') a++;    
            cmd_logtest(a); }    
  else if (!strcmp(cmd, "CLIMATE")) cmd_climate();      
  else if (!strcmp(cmd, "SCHED"))   cmd_sched();    
  else if (!strcmp(cmd, "CAL"))     board_init(BI_DDS_CAL);  
  else if (!strcmp(cmd, "EXTREME")) board_init(BI_EXTREME);  
  else if (!strncmp(cmd, "TXTEST", 6)) {        
            if (rt.state != ST_IDLE) {        
              Serial.println(F("TXTEST: автомат занят"));        
            } else {    
              const char* a = cmd + 6;    
              while (*a == ' ') a++;    
              unsigned long f = 0;    
              sscanf(a, "%lu", &f);    
              if (f && (f < 8000UL || f > 146000000UL)) {    
                Serial.println(F("TXTEST: freq вне 8 кГц..146 МГц"));    
              } else {    
                g_tx_freq_override = (uint32_t)f;    
                Serial.printf("TX: -> ST_TX_PREPARE f=%lu Hz\n",    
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
  else if (!strncmp(cmd, "VHFTUNE", 7)) {      
            const char* a = cmd + 7;      
            while (*a == ' ') a++;      
            cmd_vhftune(a); }      
  else if (!strncmp(cmd, "VHFNEAR", 7)) {      
            const char* a = cmd + 7;      
            while (*a == ' ') a++;      
            cmd_vhfnear(a); }      
  else if (!strncmp(cmd, "VHFRAW", 6)) {      
            const char* a = cmd + 6;      
            while (*a == ' ') a++;      
            cmd_vhfraw(a); }      
  else if (!strncmp(cmd, "VHFON", 5)) {    
            const char* a = cmd + 5;    
            while (*a == ' ') a++;    
            cmd_vhfon(a); }    
  else if (!strcmp(cmd, "VHFOFF")) cmd_vhfoff();      
  else if (!strncmp(cmd, "VHFCW", 5)) {        
            const char* a = cmd + 5;        
            while (*a == ' ') a++;        
            cmd_vhfcw(a); }        
  else if (!strcmp(cmd, "GPINIT")) cmd_gpinit();  
  else if (!strncmp(cmd, "GPNEAR", 6)) {  
            const char* a = cmd + 6;  
            while (*a == ' ') a++;  
            cmd_gpnear(a); }  
  else if (!strncmp(cmd, "GPRAW", 5)) {  
            const char* a = cmd + 5;  
            while (*a == ' ') a++;  
            cmd_gpraw(a); }  
  else if (!strcmp(cmd, "GPOFF")) cmd_gpoff();    
  else if (!strcmp(cmd, "DDSINIT")) cmd_ddsinit();  
  else if (!strncmp(cmd, "DDSNEAR", 7)) {  
            const char* a = cmd + 7;  
            while (*a == ' ') a++;  
            cmd_ddsnear(a); }  
  else if (!strncmp(cmd, "DDSRAW", 6)) {  
            const char* a = cmd + 6;  
            while (*a == ' ') a++;  
            cmd_ddsraw(a); }  
  else if (!strncmp(cmd, "DDSGRID", 7)) {  
            const char* a = cmd + 7;  
            while (*a == ' ') a++;  
            cmd_ddsgrid(a); }  
  else if (!strcmp(cmd, "DDSOFF")) cmd_ddsoff();  
  else if (!strcmp(cmd, "REBOOT"))  { Serial.println("reboot..."); delay(100);  
                                      rp2040.reboot(); }  
  else if (!strcmp(cmd, "WIPEDEV")) { static const uint8_t z = 0;  
                                      fm_file_write(FM_DEVICES, &z, 0);    
                                      Serial.println("DEVICES.TBL cleared"); }      
  else Serial.printf("? '%s' — HELP для списка\r\n", cmd);  
}  
  
// ----------------------------------------------------------------------------  
void serial_cmd_init() {  
  Serial.printf("\r\nRP2040_Climate_Beacon %s (%s)\r\n", BCN_VER, BCN_DAT);  
  Serial.println(F("HELP — список команд"));  
}  
  
void serial_cmd_poll() {      
  // Перепечатка баннера, когда хост поднял DTR (открыл терминал)  
  static bool was_conn = false;  
  bool conn = tud_cdc_connected();  
  if (conn && !was_conn) serial_cmd_init();  
  was_conn = conn;  
  
  // tud_cdc_* — независимо от DTR: Serial.available() молчит,    
  // если терминал не поднял DTR (многие COM-мониторы)    
  while (tud_cdc_available()) {      
    char c = (char)tud_cdc_read_char();    
    if (c == '\r' || c == '\n') {  
      if (s_len) { s_line[s_len] = 0; serial_cmd_exec(s_line); s_len = 0; }  
    } else if (c == '\b' || c == 127) {  
      if (s_len) s_len--;  
    } else if (s_len < sizeof(s_line) - 1) {  
      s_line[s_len++] = c;  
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
    FM_LOG_EMPTY,   // регион лога, пустой      
    FM_LOG_DATA,    // регион лога, есть данные      
    FM_RPT_EMPTY,   // регион отчётов, пустой      
    FM_RPT_DATA,    // регион отчётов, есть данные      
    FM_STORE,       // слоты flash_store (SET/TX/DEVICES/PASSPORT/LOG-obj)      
    FM_DATA,        // данные вне известных регионов      
} fmap_class_t;      
  
static fmap_class_t fmap_classify(uint32_t off, bool empty) {      
    const uint32_t store_off = PICO_FLASH_SIZE_BYTES - FS_STORE_BYTES;      
    if (off >= store_off) return FM_STORE;      
    if (off >= FS_LOG_FLASH_OFF &&      
        off <  FS_LOG_FLASH_OFF + FS_LOG_FLASH_LEN)      
        return empty ? FM_LOG_EMPTY : FM_LOG_DATA;      
    if (off >= FS_RPT_FLASH_OFF &&      
        off <  FS_RPT_FLASH_OFF + FS_RPT_FLASH_LEN)      
        return empty ? FM_RPT_EMPTY : FM_RPT_DATA;      
    if (empty) return FM_FREE;      
    return (off < FS_RPT_FLASH_OFF) ? FM_FW : FM_DATA;      
}      
  
static const char* fmap_name(fmap_class_t c) {    
    switch (c) {    
        case FM_FW:        return "firmware";    
        case FM_FREE:      return "free";    
        case FM_LOG_EMPTY: return "log(empty)";    
        case FM_LOG_DATA:  return "log(DATA)";      
        case FM_RPT_EMPTY: return "rpt(empty)";      
        case FM_RPT_DATA:  return "rpt(DATA)";      
        case FM_STORE:     return "flash_store";      
        default:           return "data?";    
    }    
}    

// LOGTEST [n] [t0_x10] [step_min] — тестовые записи в кольцевой лог.    
//   LOGTEST 130        — как раньше: t=23.0+i/10, epoch=now (erase-ahead)    
//   LOGTEST 40 -50 2   — 40 записей: t_clim от -5.0°C, epoch=now+i*2мин    
//                        → эпизод "заморозков" для проверки REPORT    
// TXLOOP → LOGTEST 5 → TXSTOP — deferred-очередь во время передачи.    
static void cmd_logtest(const char* arg) {    
  int n = 1, t0_x10 = 230, step_min = 0;    
  if (arg && *arg) sscanf(arg, "%d %d %d", &n, &t0_x10, &step_min);    
  if (n <= 0) n = 1;    
  if (n > 200) n = 200;   // защита от случайного "LOGTEST 99999"    
  if (step_min < 0) step_min = 0;    
    
  uint32_t ep0 = rtc_epoch();    
  uint32_t queued = 0, written = 0, failed = 0;    
  for (int i = 0; i < n; i++) {    
    bool ok = log_ring_append_at(    
      ep0 + (uint32_t)i * (uint32_t)step_min * 60UL,  // 0 → rtc_epoch() внутри    
      (int16_t)(t0_x10 + 20 + i),    // t_cpu: t0+2.0+i — видно, что тестовые    
      (int16_t)(t0_x10 + 10 + i),    // t_rtc: t0+1.0+i    
      (int16_t)(t0_x10 + i),         // t_clim: t0+i — профиль эпизода    
      (uint16_t)(10000 + i),         // press: 1000.0+i    
      (uint16_t)(200 + i));          // humid: 20.0+i    
    if (ok) {    
      if (rt.is_transmitting) queued++; else written++;    
    } else failed++;    
    if ((i & 0x1F) == 0x1F) delay(1);   // не душить loop на больших n    
  }    
  Serial.printf("LOGTEST: запрошено=%lu записано=%lu в_очередь=%lu ошибок=%lu\r\n",  
                (unsigned long)n, (unsigned long)written,  
                (unsigned long)queued, (unsigned long)failed);  
  Serial.printf("  кольцо: записей=%lu seq_next=%lu synth=%lu байт\r\n",  
                (unsigned long)log_ring_count(),  
                (unsigned long)log_ring_seq_next(),  
                (unsigned long)log_ring_synth_len());  
}  

static void cmd_fmap(void) {    
    const uint32_t FSZ  = PICO_FLASH_SIZE_BYTES;    
    const uint32_t SEC  = FLASH_SECTOR_SIZE;    
    const uint32_t NSEC = FSZ / SEC;    
    const uint8_t* base = (const uint8_t*)XIP_BASE;    
  
    Serial.printf("# fmap: flash=%lu KB sectors=%lu log=%06lx..%06lx store=%06lx..%06lx\n",    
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
            if (!empty && off < FS_RPT_FLASH_OFF) fw_end = off + SEC;   // прошивка — только до окна отчётов  
        }    
        if (s == NSEC || cls != run_cls) {    
            if (run_cls != (fmap_class_t)-1)    
                Serial.printf("# %06lx..%06lx  %4lu KB  %s\n",    
                              (unsigned long)run_start,    
                              (unsigned long)(s * SEC - 1),    
                              (unsigned long)((s * SEC - run_start) / 1024),    
                              fmap_name(run_cls));    
            run_cls = cls; run_start = s * SEC;    
        }    
        if ((s & 0x3F) == 0) Serial.flush();    
    }    
    Serial.printf("# fmap: firmware end ~0x%06lx, free before rpt ~%lu KB\n",      
                  (unsigned long)fw_end,      
                  (unsigned long)((FS_RPT_FLASH_OFF - fw_end) / 1024));      
}
