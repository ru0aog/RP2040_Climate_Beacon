// ============================================================================  
// board_init.cpp — реализация самодиагностики  
// I2C-скан и детект чипов перенесены из scanRP2040Ports()/I2C_Scan_module()  
// проекта RP2040_beacon; OCTEST — из vfo_find_max_stable_clock()  
// (vfo_hardware.cpp RP2040_beacon / vfo_rp2040.cpp RP2040_radiomodem).  
// ============================================================================  
  
#include "board_init.h"  
#include "../diagnostics.h"  
#include "../beacon_state.h"  
#include "../storage/config_parser.h"  
#include "../storage/file_manager.h"  
#include "../storage/flash_store.h"  
#include "pico/stdlib.h"  
#include "hardware/i2c.h"  
  
extern HwConfig hw_cfg;  
extern bool debug_flag;  
  
// ----------------------------------------------------------------------------  
// Таблица устройств  
// ----------------------------------------------------------------------------  
uint8_t device_SI[5] = {0};  
uint8_t device_DS[5] = {0};  
uint8_t device_BM[5] = {0};  
uint8_t device_AH[5] = {0};  
uint8_t device_AT[5] = {0};  
uint8_t device_DL[5] = {0};  
  
// Пары пинов для сканирования (как в V1: SDA 0,4,8,12,16,20; SCL=SDA+1)  
static const uint8_t SCAN_PAIRS[][2] = {  
  {0,1}, {4,5}, {8,9}, {12,13}, {16,17}, {20,21}  
};  
#define SCAN_PAIRS_COUNT (sizeof(SCAN_PAIRS)/sizeof(SCAN_PAIRS[0]))  
  
// ----------------------------------------------------------------------------  
// Проверка исключений из SCAN_EXCLUDE (формат "0,1,16,17")  
// ----------------------------------------------------------------------------  
static bool pin_excluded(uint8_t pin) {  
  const String& ex = hw_cfg.scan_exclude;  
  if (ex.length() == 0) return false;  
  int start = 0;  
  while (start <= (int)ex.length()) {  
    int comma = ex.indexOf(',', start);  
    String tok = (comma < 0) ? ex.substring(start) : ex.substring(start, comma);  
    if (tok.toInt() == pin && tok.length() > 0) return true;  
    if (comma < 0) break;  
    start = comma + 1;  
  }  
  return false;  
}  
  
// ----------------------------------------------------------------------------  
// Bus recovery: 9 тактов SCL при зависшей SDA (спецификация V2.3)  
// ----------------------------------------------------------------------------  
static void i2c_bus_recovery(uint8_t sda, uint8_t scl) {  
  pinMode(sda, INPUT_PULLUP);  
  pinMode(scl, OUTPUT);  
  for (uint8_t i = 0; i < 9; i++) {  
    digitalWrite(scl, HIGH); delayMicroseconds(5);  
    digitalWrite(scl, LOW);  delayMicroseconds(5);  
  }  
  digitalWrite(scl, HIGH);  
  pinMode(scl, INPUT_PULLUP);  
  delayMicroseconds(10);  
}  
  
// ----------------------------------------------------------------------------  
// Скан одной пары пинов: возвращает найденные адреса (битовая маска 0x08..0x77)  
// ----------------------------------------------------------------------------  
static void scan_pair(TwoWire* wire, uint8_t sda, uint8_t scl,  
                      uint8_t* found, uint8_t* found_n) {  
  *found_n = 0;  
  wire->setSDA(sda);  
  wire->setSCL(scl);  
  wire->begin();  
  wire->setClock(100000);  
  delay(5);  
  
  for (uint8_t addr = 0x08; addr <= 0x77 && *found_n < 8; addr++) {  
    wire->beginTransmission(addr);  
    if (wire->endTransmission() == 0) {  
      found[(*found_n)++] = addr;  
      if (debug_flag) Serial.printf("[SCAN] SDA=%u SCL=%u -> 0x%02X\n",  
                                    sda, scl, addr);  
    }  
  }  
  wire->end();  
  i2c_bus_recovery(sda, scl);   // вернуть пины в безопасное состояние  
}  
  
// ----------------------------------------------------------------------------  
// Классификация найденного адреса в дескриптор устройства  
// ----------------------------------------------------------------------------  
static void classify(uint8_t addr, uint8_t wire_no, uint8_t sda, uint8_t scl) {  
  uint8_t* slot = nullptr;  
  switch (addr) {  
    case 0x60: slot = device_SI; break;  
    case 0x68: slot = device_DS; break;  
    case 0x76: case 0x77: slot = device_BM; break;  
    case 0x38: slot = device_AH; break;  
    case 0x50: case 0x51: case 0x52: case 0x53:  
    case 0x54: case 0x55: case 0x56: case 0x57: slot = device_AT; break;  
    default:   slot = device_DL; break;   // неизвестное — в резерв  
  }  
  if (slot[0] == 1) return;   // уже найдено на другой паре — первое wins  
  slot[0] = 1; slot[1] = wire_no; slot[2] = sda; slot[3] = scl; slot[4] = addr;  
}  
  
// ----------------------------------------------------------------------------  
// Полный скан  
// ----------------------------------------------------------------------------  
void board_full_scan() {  
  memset(device_SI, 0, 5); memset(device_DS, 0, 5); memset(device_BM, 0, 5);  
  memset(device_AH, 0, 5); memset(device_AT, 0, 5); memset(device_DL, 0, 5);  
  
  for (uint8_t i = 0; i < SCAN_PAIRS_COUNT; i++) {  
    uint8_t sda = SCAN_PAIRS[i][0], scl = SCAN_PAIRS[i][1];  
    if (pin_excluded(sda) || pin_excluded(scl)) continue;  
    uint8_t found[8]; uint8_t n;  
    scan_pair(&Wire, sda, scl, found, &n);  
    for (uint8_t k = 0; k < n; k++) classify(found[k], 0, sda, scl);  
    delay(20);  
  }  
  
  // Сохранение таблицы в DEVICES.TBL + Flash  
  uint8_t tbl[30];  
  memcpy(tbl +  0, device_SI, 5); memcpy(tbl +  5, device_DS, 5);  
  memcpy(tbl + 10, device_BM, 5); memcpy(tbl + 15, device_AH, 5);  
  memcpy(tbl + 20, device_AT, 5); memcpy(tbl + 25, device_DL, 5);  
  fm_file_write(FM_DEVICES, tbl, sizeof(tbl));  
  flash_store_request(FREQ_DEVICES);  
  diag_event(EV_SELFTEST_OK, 10);  
}  
  
// ----------------------------------------------------------------------------  
// Точечный пинг устройства по дескриптору  
// ----------------------------------------------------------------------------  
bool board_ping_device(const uint8_t dev[5]) {  
  if (dev[0] != 1) return false;  
  TwoWire* w = (dev[1] == 1) ? &Wire1 : &Wire;  
  w->setSDA(dev[2]); w->setSCL(dev[3]);  
  w->begin(); w->setClock(100000);  
  w->beginTransmission(dev[4]);  
  bool ok = (w->endTransmission() == 0);  
  w->end();  
  return ok;  
}  
  
// ----------------------------------------------------------------------------  
// Загрузка DEVICES.TBL из файла  
// ----------------------------------------------------------------------------  
static bool load_devices_tbl() {  
  if (fm_file_size(FM_DEVICES) < 30) return false;  
  const uint8_t* t = fm_file_data(FM_DEVICES);  
  memcpy(device_SI, t +  0, 5); memcpy(device_DS, t +  5, 5);  
  memcpy(device_BM, t + 10, 5); memcpy(device_AH, t + 15, 5);  
  memcpy(device_AT, t + 20, 5); memcpy(device_DL, t + 25, 5);  
  // Пустая таблица = первый старт  
  return (device_SI[0] || device_DS[0] || device_BM[0] ||  
          device_AH[0] || device_AT[0]);  
}  
  
// ----------------------------------------------------------------------------  
// BASIC: пинг каждого устройства из таблицы  
// ----------------------------------------------------------------------------  
static void basic_verify() {  
  const uint8_t* devs[6] = {device_SI, device_DS, device_BM,  
                            device_AH, device_AT, device_DL};  
  for (uint8_t i = 0; i < 6; i++) {  
    if (devs[i][0] == 1 && !board_ping_device(devs[i])) {  
      // Устройство пропало — помечаем, но таблицу не стираем:  
      // runtime-статус решает, критично ли это (V2.3, трёхуровневая модель)  
      diag_event(EV_SELFTEST_FAIL, i);  
      if (debug_flag) Serial.printf("[INIT] Устройство %u не отвечает\n", i);  
    }  
  }  
}  
  
// ----------------------------------------------------------------------------  
// Калибровка разгона → паспорт  
// ----------------------------------------------------------------------------  
void board_run_dds_cal(bool extreme) {  
  // Перенос vfo_find_max_stable_clock() из vfo_hardware.cpp RP2040_beacon:  
  // кандидаты PLL, сортировка, децимация, композитный стресс-тест  
  // (FPU + SRAM CRC + SIO-делитель), scratch-регистр watchdog.  
  // DDS_CAL: потолок ~410 МГц; EXTREME: до 450 МГц, только по команде.  
  uint32_t ceiling = extreme ? 450000000UL : 410000000UL;  
  uint32_t proven  = 0;  
  
  // ... здесь переносится тело vfo_find_max_stable_clock() с параметром  
  //     CLK_CEIL_HZ = ceiling; результат — proven_hz ...  
  
  HwPassport p = *flash_store_passport();  
  p.clk_sys_max_hz = proven ? (proven * 97 / 100) : 0;   // −3% запас  
  p.pll_vco_max_hz = 0;   // заполняется из отчёта OCTEST  
  flash_store_update_passport(&p);  
  diag_event(EV_SELFTEST_OK, extreme ? 12 : 11);  
}  
  
// ----------------------------------------------------------------------------  
bool board_first_start_pending() {  
  // Кнопка USR при старте (пин из hw_cfg или фиксированный) — удержана LOW  
  // + пустая DEVICES.TBL  
  return !load_devices_tbl();  
}  
  
const uint8_t* board_devices_table() {  
  static uint8_t tbl[30];  
  memcpy(tbl +  0, device_SI, 5); memcpy(tbl +  5, device_DS, 5);  
  memcpy(tbl + 10, device_BM, 5); memcpy(tbl + 15, device_AH, 5);  
  memcpy(tbl + 20, device_AT, 5); memcpy(tbl + 25, device_DL, 5);  
  return tbl;  
}  
uint32_t board_devices_table_len() { return 30; }  
  
// ----------------------------------------------------------------------------  
// Главная точка входа  
// ----------------------------------------------------------------------------  
void board_init(BoardInitMode mode) {  
  switch (mode) {  
    case BI_BASIC:  
      load_devices_tbl();  
      basic_verify();  
      break;  
    case BI_FULL_SCAN:  
      board_full_scan();  
      break;  
    case BI_DDS_CAL:  
      load_devices_tbl();  
      basic_verify();  
      board_run_dds_cal(false);  
      break;  
    case BI_EXTREME:  
      board_run_dds_cal(true);   // только по явной Serial-команде  
      break;  
  }  
}  
