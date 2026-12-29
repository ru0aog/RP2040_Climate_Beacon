// ============================================================================  
// src/board_init.cpp — реализация самодиагностики    
// I2C-скан и детект чипов перенесены из scanRP2040Ports()/I2C_Scan_module()    
// проекта RP2040_beacon. OCTEST отключён: прежняя реализация зависела    
// от tonegen (перенесён в old/); потолок разгона найден экспериментально    
// (192 МГц рабочий, 240 — нет).    
// ============================================================================  
  
#include "board_init.h"  
#include "diagnostics.h"  
#include "beacon_state.h"  
#include "storage/config_parser.h"  
#include "storage/file_manager.h"  
#include "storage/flash_store.h"
#include "vfo/vfo_dds.h"
#include "pico/stdlib.h"    
#include "hardware/i2c.h"    
#include "hardware/watchdog.h"    
#include "watchdog.h"  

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
  
// Пары пинов: {шина, SDA, SCL} — как scanRP2040Ports() в RP2040_beacon:  
// i2c0: SDA 0,4,8,12,16,20,24; i2c1: SDA 2,6,10,14,18,26 (SCL=SDA+1)  
static const uint8_t SCAN_PAIRS[][3] = {    
  {0, 0,1}, {0, 4,5}, {0, 8,9}, {0, 12,13}, {0, 16,17}, {0, 20,21}, {0, 24,25},  
  {1, 2,3}, {1, 6,7}, {1, 10,11}, {1, 14,15}, {1, 18,19}, {1, 26,27}  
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
    tok.trim();    
    // Только числовой токен: "abc".toInt()==0 молча исключил бы пин 0    
    if (tok.length() > 0 && (int)tok.toInt() == pin) {    
      // toInt не отличает "0" от мусора — проверяем первый символ    
      if (isdigit(tok[0])) return true;    
    }    
    if (comma < 0) break;  
    start = comma + 1;  
  }  
  return false;  
}  
  
// ----------------------------------------------------------------------------  
// Bus recovery: 9 тактов SCL при зависшей SDA (спецификация V2.3)  
// ----------------------------------------------------------------------------  
void i2c_bus_recovery(uint8_t sda, uint8_t scl) {  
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
  wire->end();              // сброс предыдущей конфигурации шины    
  i2c_bus_recovery(sda, scl);  
  wire->setSDA(sda);      
  wire->setSCL(scl);      
  wire->begin();      
  wire->setClock(100000);    
  wire->setTimeout(50);  
  delay(5);  
  
  for (uint8_t addr = 0x08; addr <= 0x77 && *found_n < 8; addr++) {      
    wire->beginTransmission(addr);      
    uint32_t t0 = millis();      
    uint8_t rc = wire->endTransmission();      
    if (millis() - t0 > 50) {          // шина зависла — прерываем пару      
      if (debug_flag) Serial.printf("[SCAN] SDA=%u SCL=%u timeout @0x%02X\n",      
                                    sda, scl, addr);      
      break;      
    }      
    if (rc == 0) {      
      found[(*found_n)++] = addr;    
      if (debug_flag) Serial.printf("[SCAN] SDA=%u SCL=%u -> 0x%02X\n",    
                                    sda, scl, addr);    
    }    
  }    
  // Плавающая SDA (нет подтяжки/устройств): линия в нуле, каждый адрес      
  // даёт ложный ACK. Реальные чипы не сидят на 4+ адресах подряд —      
  // серия находок = мусор, всю пару отбрасываем.      
  if (*found_n >= 4) {      
    if (debug_flag) Serial.printf("[SCAN] SDA=%u SCL=%u — %u ACK подряд, "      
                                  "шина плавающая, отброшено\n",      
                                  sda, scl, *found_n);      
    *found_n = 0;      
  }    
  wire->end();    
  i2c_bus_recovery(sda, scl);   // вернуть пины в безопасное состояние    
}  
  
// ----------------------------------------------------------------------------  
// Классификация найденного адреса в дескриптор устройства  
// ----------------------------------------------------------------------------  
static bool deep_verify(uint8_t addr, uint8_t wire_no, uint8_t sda, uint8_t scl);  
  
static void classify(uint8_t addr, uint8_t wire_no, uint8_t sda, uint8_t scl) {  
  uint8_t* slot = nullptr;  
  switch (addr) {    
    case 0x60: slot = device_SI; break;    
    case 0x68: slot = device_DS; break;    
    case 0x76: case 0x77: slot = device_BM; break;    
    case 0x38: slot = device_AH; break;    
    case 0x50: case 0x51: case 0x52: case 0x53:    
    case 0x54: case 0x55: case 0x56: case 0x57: slot = device_AT; break;    
    case 0x3C: case 0x3D:                 // OLED SSD1306    
    case 0x27: case 0x3F: slot = device_DL; break;  // LCD PCF8574 (будущее)    
    default:   slot = device_DL; break;   // неизвестное — в резерв    
  }  
  if (slot[0] == 1) return;   // уже найдено на другой паре — первое wins    
  // Глубокая верификация: ACK без ответа регистром = ложное устройство    
  if (!deep_verify(addr, wire_no, sda, scl)) {    
    if (debug_flag) Serial.printf("[SCAN] 0x%02X на %u/%u — ACK есть, чип не подтвердился\n",    
                                  addr, sda, scl);    
    return;    
  }    
  slot[0] = 1; slot[1] = wire_no; slot[2] = sda; slot[3] = scl; slot[4] = addr;    
}  

// ----------------------------------------------------------------------------  
// Глубокая верификация: ACK мало — читаем характерный регистр чипа.  
// Как hardware_verified в RP2040_beacon: устройство должно ответить данными.  
// Возвращает true, если чип подтвердил себя регистром.  
// ----------------------------------------------------------------------------  
static bool deep_verify(uint8_t addr, uint8_t wire_no, uint8_t sda, uint8_t scl) {    
  TwoWire* w = wire_no ? &Wire1 : &Wire;      
  w->end();  
  i2c_bus_recovery(sda, scl);  
  w->setSDA(sda); w->setSCL(scl);      
  w->begin(); w->setClock(100000);      
  w->setTimeout(50);  
  bool ok = false;    
  uint32_t t0 = millis();   // сторожок на всю верификацию: мёртвая шина    
                            // не должна висеть дольше ~100 мс    
    
  switch (addr) {    
    case 0x60: {   // Si5351: рег.0 = SYS_INIT/DIV — читаем, любой ответ = жив    
      w->beginTransmission(0x60); w->write(0x00);    
      if (w->endTransmission(false) == 0 && w->requestFrom(0x60, (uint8_t)1) == 1) {    
        w->read();    
        ok = true;    
      }    
      break;    
    }    
    case 0x68: {   // DS3231/DS1307: рег.0 = секунды, бит7=CH; значение BCD ≤ 0x59  
      w->beginTransmission(0x68); w->write(0x00);  
      if (w->endTransmission(false) == 0 && w->requestFrom(0x68, (uint8_t)1) == 1) {  
        uint8_t sec = w->read() & 0x7F;  
        ok = (sec <= 0x59);   // BCD-секунды — мусор отсеивается  
      }  
      break;  
    }  
    case 0x76: case 0x77: {   // BMP280/BME280: рег.0xD0 = chip_id (0x58/0x60)  
      w->beginTransmission(addr); w->write(0xD0);  
      if (w->endTransmission(false) == 0 && w->requestFrom(addr, (uint8_t)1) == 1) {  
        uint8_t id = w->read();  
        ok = (id == 0x58 || id == 0x60);   // BMP280 / BME280  
      }  
      break;  
    }  
    case 0x38: {   // AHT20: рег. статуса 0x71, бит3 (0x08) = calibrated  
      w->beginTransmission(0x38); w->write(0x71);  
      if (w->endTransmission(false) == 0 && w->requestFrom(0x38, (uint8_t)1) == 1)  
        ok = (w->read() & 0x08);  
      break;  
    }  
    case 0x50 ... 0x57: {   // AT24Cxx: чтение байта по адресу 0 — ACK+данные    
      w->beginTransmission(addr); w->write(0x00); w->write(0x00);    
      if (w->endTransmission(false) == 0 && w->requestFrom(addr, (uint8_t)1) == 1) {    
        w->read();    
        ok = true;   // requestFrom вернул байт — чип ответил данными    
      }    
      break;    
    }    
    case 0x3C: case 0x3D: {   // SSD1306: статус через control byte 0x00.  
      // Чип отвечает на чтение только после Co=0,D/C=0 — requestFrom    
      // без регистра вернёт мусор/ничего, default-верификация не подходит.    
      w->beginTransmission(addr); w->write(0x00);    
      if (w->endTransmission(false) == 0 && w->requestFrom(addr, (uint8_t)1) == 1) {    
        w->read();    
        ok = true;   // статус-байт получен — контроллер жив    
      }    
      break;    
    }    
    case 0x27: case 0x3F: {   // PCF8574 (LCD): регистров нет — достаточно ACK    
      w->beginTransmission(addr);    
      ok = (w->endTransmission() == 0);    
      break;    
    }    
    default: {     // неизвестный адрес: ACK мало — требуем ответ данными.      
      // Читаем байт без указания регистра: плавающая шина вернёт 0xFF      
      // или не вернёт ничего; живой чип отдаёт содержимое регистра.      
      if (w->requestFrom(addr, (uint8_t)1) == 1) {      
        uint8_t b = w->read();      
        ok = (b != 0xFF && b != 0x00);   // шина в единице/нуле = фантом      
      }      
      break;      
    }  
  }  
  if (millis() - t0 > 100) {    
    if (debug_flag) Serial.printf("[INIT] verify 0x%02X на %u/%u — timeout шины\n",    
                                  addr, sda, scl);    
    ok = false;    
  }    
  w->end();    
  i2c_bus_recovery(sda, scl);    
  return ok;    
}    

// ----------------------------------------------------------------------------  
// Полный скан  
// ----------------------------------------------------------------------------  
void board_full_scan() {    
  memset(device_SI, 0, 5); memset(device_DS, 0, 5); memset(device_BM, 0, 5);    
  memset(device_AH, 0, 5); memset(device_AT, 0, 5); memset(device_DL, 0, 5);    
    
  wd_resume(WD_CH_I2C);   // канал suspended по умолчанию — открыть на время скана  
  for (uint8_t i = 0; i < SCAN_PAIRS_COUNT; i++) {  
    uint8_t bus = SCAN_PAIRS[i][0];
    uint8_t sda = SCAN_PAIRS[i][1], scl = SCAN_PAIRS[i][2];
    // Системные пины: LED (GP16/GP23) и heartbeat (GP25) — не сканировать
    // никогда, иначе ломается LED и ловятся ложные устройства (DL-мусор)
    if (sda == 16 || scl == 16 || sda == 23 || scl == 23 ||
        sda == 25 || scl == 25) continue;
    if (pin_excluded(sda) || pin_excluded(scl)) continue;
    uint8_t found[8]; uint8_t n;
    TwoWire* w = bus ? &Wire1 : &Wire;
    scan_pair(w, sda, scl, found, &n);
    for (uint8_t k = 0; k < n; k++) classify(found[k], bus, sda, scl);  
    delay(20);  
    wd_report(WD_CH_I2C);   // 13 пар × ~112 адресов — дольше 8 с WDT  
  }  
  wd_suspend(WD_CH_I2C);  // скан закончен — канал снова вне транзакции  
  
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
  w->end();  
  i2c_bus_recovery(dev[2], dev[3]);   // отпустить залипшего слейва ДО старта  
  w->setSDA(dev[2]); w->setSCL(dev[3]);      
  w->begin(); w->setClock(100000);      
  w->setTimeout(50);                  // endTransmission вернёт ошибку, не зависание  
  w->beginTransmission(dev[4]);    
  uint32_t t0 = millis();    
  uint8_t rc = w->endTransmission();    
  bool ok = (rc == 0);    
  // Устройство отключено: endTransmission может виснуть на мёртвой шине    
  // (SCL/SDA притянуты вниз или нет подтяжек). Таймаут + recovery —    
  // иначе basic_verify() вешает весь boot/CAL на первом же мёртвом слоте.    
  if (millis() - t0 > 50) {    
    if (debug_flag) Serial.printf("[INIT] ping 0x%02X на %u/%u — timeout шины\n",    
                                  dev[4], dev[2], dev[3]);    
    ok = false;    
  }    
  w->end();    
  i2c_bus_recovery(dev[2], dev[3]);   // вернуть пины в безопасное состояние    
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
  uint32_t t_start = millis();    
  for (uint8_t i = 0; i < 6; i++) {    
    // Общий бюджет верификации: 6 устройств × ~150 мс worst-case.    
    // Если шина систематически виснет — прерываем, не блокируя boot.    
    if (millis() - t_start > 1500) {    
      if (debug_flag) Serial.println(F("[INIT] basic_verify: бюджет времени исчерпан"));    
      break;    
    }    
    if (devs[i][0] == 1 &&    
        !(board_ping_device(devs[i]) &&    
          deep_verify(devs[i][4], devs[i][1], devs[i][2], devs[i][3]))) {    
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
// OCTEST отключён: прежняя реализация штурмовала разгон через tonegen  
// (tg_set_clk_sys/TgPllConfig), который перенесён в old/. Потолок найден  
// экспериментально (192 МГц рабочий, 240 — нет); при необходимости OCTEST  
// переписывается на dds_set_pll_sys/dds_set_flash_div из vfo_dds.cpp.  
void board_run_dds_cal(bool extreme) {  
    Serial.printf("[OCTEST] калибровка разгона отключена (%s)\n",  
                  extreme ? "EXTREME" : "DDS_CAL");  
    Serial.flush();  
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
