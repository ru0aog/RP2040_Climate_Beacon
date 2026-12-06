// ============================================================================  
// serial_cmd.cpp — командный интерфейс по USB CDC  
// Команды (регистр не важен, Enter = '\n' или '\r'):  
//   HELP          — список команд  
//   STATUS        — состояние автомата, RTC, VFO, датчиков  
//   SCAN          — принудительный I2C-скан (board_init BI_FULL_SCAN)  
//   DEVICES       — дамп DEVICES.TBL  
//   FMTEST        — диагностика RAM-диска и MSC (главное для текущей отладки)  
//   FMTABLE       — таблица файлов (кластеры, размеры)  
//   LOGDUMP       — содержимое LOG.TXT в порт  
//   CLIMATE       — статистика climate (min/max/avg, число замеров)  
//   CAL           — запуск DDS_CAL (разгон + паспорт)  
//   EXTREME       — запуск EXTREME-калибровки (только вручную!)  
//   TXTEST        — одна тестовая JTTY-передача вне расписания  
//   REBOOT        — перезагрузка  
//   WIPEDEV       — стереть DEVICES.TBL (следующий старт = первый)  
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
#include "vfo/vfo.h"  
#include <Adafruit_TinyUSB.h>  
  
extern Adafruit_USBD_MSC usb_msc;   // определён в file_manager.cpp  
extern BeaconRuntime rt;  
extern HwConfig hw_cfg;  
extern TxConfig tx_cfg;  
  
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
  Serial.println(F("HELP STATUS SCAN DEVICES FMTEST FMTABLE LOGDUMP"));  
  Serial.println(F("CLIMATE CAL EXTREME TXTEST REBOOT WIPEDEV"));  
}  
  
static void cmd_status() {  
  Serial.printf("state=%d usb=%d rtc_valid=%d vfo=%d sensors=%d tx=%d\r\n",  
    (int)rt.state, (int)rt.usb_connected, (int)rt.rtc_time_valid,  
    (int)rt.vfo_ready, (int)rt.sensors_ready, (int)rt.is_transmitting);  
  Serial.printf("uptime=%lu ms  heap_free~%u\r\n",  
    (unsigned long)millis(), (unsigned)rp2040.getFreeHeap());  
}  
  
static void cmd_fmtable() {  
  static const char* names[FM_FILE_COUNT] =    
    {"SET.TXT","TX.TXT","README.TXT","SHEM.GIF","DEVICES.TBL","LOG.TXT"};    
  for (uint8_t i = 0; i < FM_FILE_COUNT; i++) {    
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
  const uint8_t* p = fm_file_data(FM_LOG);  
  uint32_t n = fm_file_size(FM_LOG);  
  Serial.printf("--- LOG.TXT (%lu байт) ---\r\n", (unsigned long)n);  
  for (uint32_t i = 0; i < n; i++) Serial.write(p[i]);  
  Serial.println();  
}  
  
static void cmd_climate() {  
  const ClimateStats* st = climate_stats();  
  Serial.printf("samples=%u valid=%d\r\n", climate_sample_count(), (int)st->valid);  
  if (st->valid) {  
    Serial.printf("Tmin=%.1f Tmax=%.1f Tavg=%.1f Pavg=%.1f Havg=%.1f\r\n",  
      st->t_min, st->t_max, st->t_avg, st->p_avg, st->h_avg);    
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
  
// ----------------------------------------------------------------------------  
// Диспетчер  
// ----------------------------------------------------------------------------  
static void serial_cmd_exec(char* cmd) {  
  // обрезка пробелов, верхний регистр  
  while (*cmd == ' ') cmd++;  
  for (char* p = cmd; *p; p++) *p = toupper(*p);  
  if (!*cmd) return;  
  
  if      (!strcmp(cmd, "HELP"))    cmd_help();  
  else if (!strcmp(cmd, "STATUS"))  cmd_status();  
  else if (!strcmp(cmd, "SCAN"))    board_init(BI_FULL_SCAN);  
  else if (!strcmp(cmd, "DEVICES")) cmd_devices();  
  else if (!strcmp(cmd, "FMTEST"))  cmd_fmtest();  
  else if (!strcmp(cmd, "FMTABLE")) cmd_fmtable();  
  else if (!strcmp(cmd, "LOGDUMP")) cmd_logdump();  
  else if (!strcmp(cmd, "CLIMATE")) cmd_climate();  
  else if (!strcmp(cmd, "CAL"))     board_init(BI_DDS_CAL);  
  else if (!strcmp(cmd, "EXTREME")) board_init(BI_EXTREME);  
  else if (!strcmp(cmd, "TXTEST"))  beacon_set_state(ST_TX_PREPARE);  
  else if (!strcmp(cmd, "REBOOT"))  { Serial.println("reboot..."); delay(100);  
                                      rp2040.reboot(); }  
  else if (!strcmp(cmd, "WIPEDEV")) { uint8_t z[64] = {0};  
                                      fm_file_write(FM_DEVICES, z, sizeof(z));  
                                      Serial.println("DEVICES.TBL cleared"); }  
  else Serial.printf("? '%s' — HELP для списка\r\n", cmd);  
}  
  
// ----------------------------------------------------------------------------  
void serial_cmd_init() {  
  Serial.printf("\r\nRP2040_Climate_Beacon %s (%s)\r\n", BCN_VER, BCN_DAT);  
  Serial.println(F("HELP — список команд"));  
}  
  
void serial_cmd_poll() {  
  while (Serial.available()) {  
    char c = (char)Serial.read();  
    if (c == '\r' || c == '\n') {  
      if (s_len) { s_line[s_len] = 0; serial_cmd_exec(s_line); s_len = 0; }  
    } else if (c == '\b' || c == 127) {  
      if (s_len) s_len--;  
    } else if (s_len < sizeof(s_line) - 1) {  
      s_line[s_len++] = c;  
    }  
  }  
}  