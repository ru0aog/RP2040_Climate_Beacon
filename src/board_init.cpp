// ============================================================================  
// board_init.cpp — реализация самодиагностики  
// I2C-скан и детект чипов перенесены из scanRP2040Ports()/I2C_Scan_module()  
// проекта RP2040_beacon; OCTEST — из vfo_find_max_stable_clock()  
// (vfo_hardware.cpp RP2040_beacon / vfo_rp2040.cpp RP2040_radiomodem).  
// ============================================================================  
  
#include "board_init.h"  
#include "diagnostics.h"  
#include "beacon_state.h"  
#include "storage/config_parser.h"  
#include "storage/file_manager.h"  
#include "storage/flash_store.h"  
#include "pico/stdlib.h"  
#include "hardware/i2c.h"  
#include "hardware/pll.h"  
#include "hardware/vreg.h"  
#include "hardware/divider.h"  
#include "hardware/watchdog.h"  
#include "hardware/structs/pll.h"  
#include "hardware/structs/ssi.h"  
#include "vfo/tonegen.h"  
#include "trx/core_sync.h"
#include "led.h"                    // led_set/led_off — вспышка на ступени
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
// Перенос vfo_find_max_stable_clock() из vfo_hardware.cpp RP2040_beacon.  
// __not_in_flash_func обязателен: tg_set_clk_sys роняет clk_sys на XOSC,  
// код должен исполняться из RAM.  
void __not_in_flash_func(board_run_dds_cal)(bool extreme) {  
  const uint64_t CLK_START_HZ = TG_CLK_SYS_NOMINAL_HZ;  
  const uint64_t CLK_CEIL_HZ  = extreme ? 450000000ULL : 410000000ULL;  
  
  // Scratch-регистр watchdog: при зависании после ребута читаем МГц ступени  
  volatile uint32_t* scratch = &watchdog_hw->scratch[0];  
  
  // Значения выше VREG_VOLTAGE_1_30 — прямая запись в поле VSEL регистра    
  // (SDK-enum заканчивается на 1.30 В; 0xD=1.35В, 0xE=1.40В, 0xF=1.45В).  
  struct VselStep { uint64_t max_hz; uint32_t vsel; };    
  const VselStep vsel_table[] = {  
      { 150000000ULL, VREG_VOLTAGE_1_15 },  
      { 200000000ULL, VREG_VOLTAGE_1_20 },  
      { 250000000ULL, VREG_VOLTAGE_1_25 },  
      { 450000000ULL, VREG_VOLTAGE_1_30 },   // 0x0F — аппаратный максимум VREG  
  };  
  const size_t vsel_table_size = sizeof(vsel_table) / sizeof(vsel_table[0]);  
  
  struct Candidate { uint32_t fbdiv, p1, p2, refdiv; uint64_t clk_sys_hz; };  
  static Candidate cand[256];         // ~6 КБ — достаточно для сетки ступеней
  const int CAND_CAP = (int)(sizeof(cand) / sizeof(cand[0]));  
  bool cand_overflow = false;  
  int cand_count = 0;  
  
  // 1. СБОР КАНДИДАТОВ  
  uint32_t refdiv = 1; {  
      uint64_t f_ref = tg_calibrated_xosc_hz() / refdiv;  
      for (uint32_t fbdiv = 30; fbdiv <= 320; fbdiv++) {  
          uint64_t vco_hz = (uint64_t)fbdiv * f_ref;  
          if (vco_hz < 750000000ULL) continue;            // даташит: VCO ≥ 750 МГц  
          if (vco_hz > tg_effective_pll_max()) continue;  // паспортный потолок VCO  
          for (uint32_t p1 = 2; p1 <= 7; p1++) {  
              for (uint32_t p2 = 1; p2 <= 7; p2++) {  
                  if (p1 < p2) continue;                  // ВЧ-правило p1 >= p2  
                  uint64_t cs = vco_hz / ((uint64_t)p1 * p2);  
                  if (cs <= CLK_START_HZ || cs > CLK_CEIL_HZ) continue;  
                  if (cand_count >= CAND_CAP) { cand_overflow = true; goto cand_done; }  
                  cand[cand_count++] = { fbdiv, p1, p2, refdiv, cs };  
              }  
          }  
      }  
  }  
cand_done:  
  
  // 2. СОРТИРОВКА снизу вверх по clk_sys_hz  
  for (int a = 0; a < cand_count - 1; a++) {  
      for (int b = a + 1; b < cand_count; b++) {  
          if (cand[b].clk_sys_hz < cand[a].clk_sys_hz) {  
              Candidate t = cand[a]; cand[a] = cand[b]; cand[b] = t;  
          }  
      }  
  }  
  
  // 3. Дедупликация: при равной частоте — вариант с большим fbdiv/refdiv  
  {  
      int w_pos = 0;  
      for (int r = 0; r < cand_count; r++) {  
          if (w_pos > 0 && cand[r].clk_sys_hz == cand[w_pos - 1].clk_sys_hz) {  
              uint64_t vco_cur   = (uint64_t)cand[r].fbdiv / cand[r].refdiv;  
              uint64_t vco_saved = (uint64_t)cand[w_pos - 1].fbdiv / cand[w_pos - 1].refdiv;  
              if (vco_cur > vco_saved) cand[w_pos - 1] = cand[r];  
          } else {  
              cand[w_pos++] = cand[r];  
          }  
      }  
      cand_count = w_pos;  
  }  
  
  bool max_ok = false;  
  static uint32_t stress_buf[256];    // 1 КБ — SRAM-CRC тест
  TgPllConfig ceiling_cfg = tg_pll_nominal;  
  
  Serial.printf("[OCTEST] Прогон %s. Ступеней: %d%s\n",  
                extreme ? "EXTREME" : "DDS_CAL",  
                cand_count, cand_overflow ? " [OVERFLOW]" : "");  
  Serial.printf("[OCTEST] USB может кратковременно отваливаться — это норма\n");  
  Serial.flush();  
  delay(200);  
  
  // Децимация сетки: не более ~80 ступеней, последний кандидат — всегда  
  {  
      const int MAX_STEPS = 80;  
      if (cand_count > MAX_STEPS) {  
          int stride = (cand_count + MAX_STEPS - 1) / MAX_STEPS;  
          int w = 0;  
          for (int i = 0; i < cand_count; i += stride) cand[w++] = cand[i];  
          if (cand[w - 1].clk_sys_hz != cand[cand_count - 1].clk_sys_hz)  
              cand[w++] = cand[cand_count - 1];  
          cand_count = w;  
      }  
  }  
  
  // Паркуем Core 1 на весь прогон: tg_poll() там крутит дизер и пишет    
  // в PIO — под скачущим clk_sys это лишний риск.    
  bool c1_parked = core_sync_park_core1(500);    
  if (!c1_parked)    
      Serial.printf("[OCTEST] WARN: Core 1 не припарковался — продолжаем\n");    
    
  // Канальные дедлайны на время прогона: wd_service() в loop() не выполняется,    
  // кормим железо напрямую watchdog_update() внутри цикла.    
  wd_suspend(WD_CH_STATE);    
  wd_suspend(WD_CH_TX);    
  wd_suspend(WD_CH_FLASH);    
  
  // 4. ГОРЯЧИЙ ЦИКЛ СТРЕСС-ТЕСТА  
  for (int i = 0; i < cand_count; i++) {  
  
      uint32_t vsel = VREG_VOLTAGE_1_30;    
      for (size_t k = 0; k < vsel_table_size; k++) {    
          if (cand[i].clk_sys_hz <= vsel_table[k].max_hz) {    
              vsel = vsel_table[k].vsel;    
              break;    
          }    
      }    
  
      TgPllConfig step_cfg = {  
          cand[i].fbdiv, cand[i].p1, cand[i].p2,  
          cand[i].clk_sys_hz, (uint32_t)vsel, true, cand[i].refdiv  
      };  
  
      *scratch = (uint32_t)(cand[i].clk_sys_hz / 1000000ULL);  
  
      tonegen_set_clk_sys(step_cfg, (uint32_t)vsel);  
  
      // --- Композитный тест ядра ---  
      volatile uint32_t crc = 0xDEADBEEF;  
      uint32_t t0;  
  
      // Фаза 1: арифметика + FPU  
      {  
          volatile float acc_f = 1.000001f;  
          volatile uint32_t acc_i = 2654435761u;  
          t0 = millis();  
          while (millis() - t0 < 80) {  
              for (int n = 0; n < 1000; n++) {  
                  acc_f = acc_f * acc_f + 0.5f;  
                  acc_i = acc_i * 1664525u + 1013904223u;  
              }  
          }  
          crc ^= (uint32_t)acc_i;  
      }  
  
      // Фаза 2: AHB-запись в SRAM    
      const int SB_N = (int)(sizeof(stress_buf) / sizeof(stress_buf[0]));    
      t0 = millis();    
      while (millis() - t0 < 40) {    
          for (int w = 0; w < SB_N; w++) stress_buf[w] = crc + (uint32_t)w;    
          crc++;    
      }    
    
      // Фаза 3: AHB-чтение с CRC-верификацией    
      {    
          bool sram_ok = true;    
          t0 = millis();    
          while (millis() - t0 < 40 && sram_ok) {    
              for (int w = 0; w < SB_N; w++) {    
                  if (stress_buf[w] != crc - 1u + (uint32_t)w) { sram_ok = false; break; }    
              }    
          }    
          if (!sram_ok) {  
              Serial.printf("[OCTEST] FAIL (SRAM CRC) clk_sys=%lu MHz\n",  
                            (unsigned long)(step_cfg.clk_sys_hz / 1000000ULL));  
              goto octest_done;  
          }  
      }  
  
      // Фаза 4: аппаратный делитель SIO  
      {  
          bool div_ok = true;  
          uint32_t num = crc | 1u;  
          t0 = millis();  
          while (millis() - t0 < 40 && div_ok) {  
              for (int n = 0; n < 2000; n++) {  
                  num = num * 1664525u + 1013904223u;  
                  uint32_t den = (num >> 16) | 1u;  
                  uint32_t q = hw_divider_u32_quotient(num, den);  
                  uint32_t r = hw_divider_u32_remainder(num, den);  
                  if (q * den + r != num || r >= den) { div_ok = false; break; }  
                  crc ^= q ^ (r << 16);  
              }  
          }  
          if (!div_ok) {  
              Serial.printf("[OCTEST] FAIL (SIO DIV) clk_sys=%lu MHz\n",  
                            (unsigned long)(step_cfg.clk_sys_hz / 1000000ULL));  
              goto octest_done;  
          }  
      }  
  
      (void)crc;    
      watchdog_update();            // кормим железо напрямую — loop() не крутится    
      wd_report(WD_CH_MAIN_LOOP);   // и отчёт по каналу для статистики    
  
      {  
          bool is_locked = (pll_sys_hw->cs & PLL_CS_LOCK_BITS) != 0;  
          uint32_t vco_mhz = (uint32_t)(((uint64_t)step_cfg.fbdiv *  
                                        tg_calibrated_xosc_hz()) /  
                                       (1000000ULL * step_cfg.refdiv));  
          Serial.printf("[OCTEST] OK clk_sys=%lu MHz refdiv=%lu fbdiv=%lu "  
                        "p1=%lu p2=%lu VCO=%lu MHz LOCK=%s VSEL=%u BAUDR=%u\n",  
                        (unsigned long)(step_cfg.clk_sys_hz / 1000000ULL),  
                        (unsigned long)step_cfg.refdiv,  
                        (unsigned long)step_cfg.fbdiv,  
                        (unsigned long)step_cfg.p1,  
                        (unsigned long)step_cfg.p2,  
                        (unsigned long)vco_mhz,  
                        is_locked ? "YES" : "LOST!",  
                        (unsigned)vsel,  
                        (unsigned)ssi_hw->baudr);  
          Serial.flush();  
      }  
  
      ceiling_cfg = step_cfg;  
      max_ok = true;  
  
      // Промежуточная запись потолка во Flash — только на номинале:  
      // откат -> сохранение -> возврат на ступень. При зависании паспорт  
      // уже содержит последний доказанный результат.  
      {  
          uint32_t proven_hz = (uint32_t)((step_cfg.clk_sys_hz * 97ULL) / 100ULL);  
          tonegen_set_clk_sys(tg_pll_nominal, VREG_VOLTAGE_DEFAULT);
          // Вспышка красным на пройденной ступени — только на номинале:  
          // тайминги WS2812 bit-bang рассчитаны на ~133 МГц, на разгоне  
          // светодиод получит мусор. GP25 мигает вместе с RGB.  
          led_set(50, 0, 0);  
          sio_hw->gpio_set = (1u << 25);  
          delay(30);  
          led_off();  
          sio_hw->gpio_clr = (1u << 25);
          //
          HwPassport p = *flash_store_passport();    
          p.clk_sys_max_hz = proven_hz;    
          flash_store_update_passport(&p);    
          flash_store_commit();   // немедленная запись: до ребута коммит из loop() не дойдёт    
          Serial.printf("[OCTEST] flash: clk_sys_max=%lu Hz\n",  
                        (unsigned long)proven_hz);  
          Serial.flush();  
          tonegen_set_clk_sys(step_cfg, (uint32_t)vsel);  
      }  
  }  
  
octest_done:          
  *scratch = 0;   // маркер снят: 0 = чистый выход, setup() не напечатает ложный "died at"  
  tonegen_set_clk_sys(tg_pll_nominal, VREG_VOLTAGE_DEFAULT);        
  if (c1_parked) core_sync_unpark_core1();        
  // Отчёт ПЕРЕД взводом: wd_resume не трогает last_report_ms,        
  // без отчёта канал стартует с дедлайном, протухшим на время прогона        
  // (именно так умерли WD_CH_TX, затем WD_CH_FLASH после EXTREME).        
  wd_report(WD_CH_STATE);        
  wd_report(WD_CH_FLASH);        
  wd_resume(WD_CH_STATE);        
  wd_resume(WD_CH_FLASH);        
  // WD_CH_TX НЕ взводим: канал отчитывается только внутри передачи,        
  // сам взведётся при старте TX.              
  
  if (max_ok) {  
      Serial.printf("[OCTEST] Потолок стабильности: %lu MHz\n",  
                    (unsigned long)(ceiling_cfg.clk_sys_hz / 1000000ULL));  
      // Поднимаем лимиты tonegen сразу — boost заработает без ребута  
      tonegen_set_clock_limits((uint32_t)(ceiling_cfg.clk_sys_hz * 97ULL / 100ULL), 0);  
  } else {  
      Serial.printf("[OCTEST] Ни одной ступени выше номинала не прошло\n");  
  }  
  Serial.flush();  
  diag_event(EV_SELFTEST_OK, extreme ? 12 : 11);  
}  

// Запись одного поля паспорта; 0 = поле не трогаем  
static void persist_clock_limits(uint32_t clk_sys_max_hz, uint32_t pll_vco_max_hz) {  
  HwPassport p = *flash_store_passport();  
  if (clk_sys_max_hz) p.clk_sys_max_hz  = clk_sys_max_hz;  
  if (pll_vco_max_hz) p.pll_vco_max_hz  = pll_vco_max_hz;  
  flash_store_update_passport(&p);  
  flash_store_commit();  
}  

// ----------------------------------------------------------------------------  
// СВЧ-штурм PLL: поиск потолка VCO (порт vfo_test_pll_extreme_shurm)  
// postdiv зажат на 7x7=49 — ядро остаётся <150 МГц, VCO штурмует предел.  
// Результат: HwPassport.pll_vco_max_hz = последний доказанный VCO -3%.  
// ----------------------------------------------------------------------------  
static void __not_in_flash_func(board_run_vco_storm)(void) {  
  // Питание на максимум, периферия от clk_sys  
  vreg_set_voltage(VREG_VOLTAGE_1_30);  
  busy_wait_us(2000);  
  clock_configure(clk_peri, 0,  
                  CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,  
                  48 * MHZ, 48 * MHZ);  
  busy_wait_us(2000);  
  
  Serial.printf("\n=========== VCO-STORM: штурм PLL за барьер ===========\r\n");  
  Serial.printf("[VCO] Опора XOSC, postdiv=7x7, ядро <150 МГц\r\n");  
  Serial.flush();  
  busy_wait_us(10000);  
  
  // Парковка Core 1 и сторожевые каналы — как в OCTEST  
  bool c1_parked = core_sync_park_core1(500);  
  wd_suspend(WD_CH_STATE);  
  wd_suspend(WD_CH_TX);  
  wd_suspend(WD_CH_FLASH);  
  
  volatile uint32_t* scratch = &watchdog_hw->scratch[0];  
  
  const uint32_t rosc_hz = 12000000UL;   // XOSC 12 МГц (или xosc_khz()*1000)  
  const uint32_t target_p1 = 7, target_p2 = 7;  
  static volatile uint32_t storm_ram[512];  
  
  for (uint32_t fb = 90; fb <= 320; fb++) {  
    uint64_t vco_hz = (uint64_t)fb * rosc_hz;  
    uint32_t clk_sys_hz = (uint32_t)(vco_hz / (target_p1 * target_p2));  
  
    // Ядро за пределами безопасных 150 МГц — стоп  
    if (clk_sys_hz > 150000000u) {  
      Serial.printf("[VCO] Стоп: clk_sys=%lu МГц — предел ядра\r\n",  
                    (unsigned long)(clk_sys_hz / 1000000u));  
      break;  
    }  
  
    uint32_t ssi_baud = (clk_sys_hz + 48000000u - 1) / 48000000u;  
    ssi_baud = (ssi_baud + 1u) & ~1u;  
    if (ssi_baud < 2u) ssi_baud = 2u;  
    if (ssi_baud > 34u) ssi_baud = 34u;  
  
    *scratch = fb;   // маркер ступени (fbdiv, не МГц!)  
  
    bool sram_failed = false;  
    uint32_t ints = save_and_disable_interrupts();  
  
    pll_sys_hw->fbdiv_int = fb;  
    pll_sys_hw->prim = (target_p1 << PLL_PRIM_POSTDIV1_LSB) |  
                       (target_p2 << PLL_PRIM_POSTDIV2_LSB);  
    ssi_hw->ssienr = 0; ssi_hw->baudr = ssi_baud; ssi_hw->ssienr = 1;  
  
    volatile uint32_t timeout = 30000;  
    while (!(pll_sys_hw->cs & PLL_CS_LOCK_BITS) && --timeout);  
  
    clock_configure(clk_sys,  
                    CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
                    CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
                    clk_sys_hz, clk_sys_hz);  
  
    // Стресс ОЗУ  
    uint32_t pattern = 0x55AA55AAUL ^ fb;  
    for (int w = 0; w < 512; w++) storm_ram[w] = pattern + w;  
    for (int w = 0; w < 512; w++)  
      if (storm_ram[w] != (uint32_t)(pattern + w)) { sram_failed = true; break; }  
  
    watchdog_update();  
    restore_interrupts(ints);  
  
    bool is_locked = (pll_sys_hw->cs & PLL_CS_LOCK_BITS) != 0;  
    Serial.printf("[VCO] FB=%3lu VCO=%4lu MHz core=%3lu MHz LOCK=%s RAM=%s\r\n",  
                  (unsigned long)fb,  
                  (unsigned long)(vco_hz / 1000000ULL),  
                  (unsigned long)(clk_sys_hz / 1000000u),  
                  is_locked ? "YES" : "LOST",  
                  sram_failed ? "FAIL" : "OK");  
    Serial.flush();  
  
    if (!is_locked || sram_failed) {  
      Serial.printf("[VCO] Срыв петли на VCO=%lu МГц\r\n",  
                    (unsigned long)(vco_hz / 1000000ULL));  
      break;  
    }  
  
    // Фиксация шага: откат на номинал → запись flash → возврат на ступень  
    uint32_t proven_vco = (uint32_t)((vco_hz * 97ULL) / 100ULL);  
    tonegen_set_clk_sys(tg_pll_nominal, VREG_VOLTAGE_DEFAULT);  
    persist_clock_limits(0, proven_vco);   // 0 = не трогаем clk_sys_max  
    Serial.printf("[VCO] flash: pll_vco_max=%lu Hz\r\n",  
                  (unsigned long)proven_vco);  
    Serial.flush();  
          // Вспышка красным на пройденной ступени — только на номинале:  
          // тайминги WS2812 bit-bang рассчитаны на ~133 МГц, на разгоне  
          // светодиод получит мусор. GP25 мигает вместе с RGB.  
          led_set(0, 0, 50);  
          sio_hw->gpio_set = (1u << 25);  
          delay(30);  
          led_off();  
          sio_hw->gpio_clr = (1u << 25);
          //
    vreg_set_voltage(VREG_VOLTAGE_1_30);  
    busy_wait_us(500);  
    uint32_t ints2 = save_and_disable_interrupts();  
    pll_sys_hw->fbdiv_int = fb;  
    pll_sys_hw->prim = (target_p1 << PLL_PRIM_POSTDIV1_LSB) |  
                       (target_p2 << PLL_PRIM_POSTDIV2_LSB);  
    ssi_hw->ssienr = 0; ssi_hw->baudr = ssi_baud; ssi_hw->ssienr = 1;  
    volatile uint32_t t2 = 30000;  
    while (!(pll_sys_hw->cs & PLL_CS_LOCK_BITS) && --t2);  
    clock_configure(clk_sys,  
                    CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
                    CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
                    clk_sys_hz, clk_sys_hz);  
    restore_interrupts(ints2);  
  }  
  
  // Выход — как octest_done  
  *scratch = 0;  
  tonegen_set_clk_sys(tg_pll_nominal, VREG_VOLTAGE_DEFAULT);  
  if (c1_parked) core_sync_unpark_core1();  
  wd_report(WD_CH_STATE);  wd_resume(WD_CH_STATE);  
  // WD_CH_TX и WD_CH_FLASH остаются suspended — взводятся своими операциями  
  Serial.println("[VCO] Тест завершён, номинал восстановлен");  
  Serial.flush();  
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
      board_run_vco_storm();
      board_run_dds_cal(false);  
      break;  
    case BI_EXTREME:
      board_run_dds_cal(true);   // только по явной Serial-команде  
      break;  
  }  
}  
