// ============================================================================  
// sensors.cpp — драйверы AHT20/BME280/BMP280/BMP180 + управление питанием  
// Регистровые последовательности перенесены из bme280.cpp (RP2040_beacon):  
//  - BME280/BMP280: chip_id 0xD0, ctrl_meas 0xF4, данные 0xF7..0xFE,  
//    компенсация по даташиту Bosch;  
//  - BMP180: chip_id 0x55 по 0xD0, UT/UP через 0xF4, компенсация AC1..MD;  
//  - AHT20: init 0xBE, trigger 0xAC 0x33 0x00, 6 байт + CRC-8.  
// ============================================================================  
  
#include "sensors.h"    
#include "diagnostics.h"    
#include "beacon_state.h"
#include "src/led.h"
#include "board_init.h"            // device_BM, device_AH, device_DS    
#include "storage/config_parser.h"   // hw_cfg (pin_pwr_bm)    
    
extern HwConfig hw_cfg;    
    
// Адреса по умолчанию — fallback, если таблица устройств пуста    
#define AHT20_ADDR    0x38    
#define BME_ADDR_LOW  0x76    
#define BME_ADDR_HIGH 0x77    
    
static uint8_t s_aht_addr = AHT20_ADDR;   // фактический адрес AHT20    
  
// ----------------------------------------------------------------------------  
// Состояние  
// ----------------------------------------------------------------------------  
static TwoWire* s_wire      = nullptr;    
static const uint8_t* s_dev = nullptr;    // дескриптор шины датчиков (BM или AH)    
static uint8_t  s_found     = 0;          // битовая маска SensorKind    
static uint8_t  s_bme_addr  = 0;          // адрес BME/BMP (0 = нет)    
static uint8_t  s_bme_kind  = SENS_NONE;  // какой именно Bosch    
static bool     s_shared_with_rtc = false; // датчики на шине RTC    
  
// Калибровочные коэффициенты BME280/BMP280 (dig_T1..T3, dig_P1..P9, dig_H1..H6)  
static uint16_t dig_T1; static int16_t dig_T2, dig_T3;  
static uint16_t dig_P1; static int16_t dig_P2, dig_P3, dig_P4, dig_P5,  
                                    dig_P6, dig_P7, dig_P8, dig_P9;  
static uint8_t  dig_H1, dig_H3; static int16_t dig_H2, dig_H4, dig_H5;  
static int8_t   dig_H6;  
static int32_t  t_fine;   // промежуточная для компенсации Bosch  
  
// ============================================================================  
// I2C-примитивы  
// ============================================================================  
static bool wr8(uint8_t addr, uint8_t reg, uint8_t val) {  
  s_wire->beginTransmission(addr);  
  s_wire->write(reg); s_wire->write(val);  
  return s_wire->endTransmission() == 0;  
}  
  
static bool rd_n(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t n) {  
  s_wire->beginTransmission(addr);  
  s_wire->write(reg);  
  if (s_wire->endTransmission(false) != 0) return false;  
  if (s_wire->requestFrom(addr, n) != n) return false;  
  for (uint8_t i = 0; i < n; i++) buf[i] = s_wire->read();  
  return true;  
}  

// Перепривязка шины к пинам датчиков — паттерн I2C_*_restart() из RP2040_beacon.  
// Если на контроллере Wire появится второе устройство на другой паре пинов,  
// перед каждым замером возвращаем контроллер на свою пару.  
static void sensors_bus_restart(void) {    
  if (!s_dev || !s_wire) return;    
  s_wire->end();    
  i2c_bus_recovery(s_dev[2], s_dev[3]);  // слейв мог держать SDA    
  s_wire->setSDA(s_dev[2]);    
  s_wire->setSCL(s_dev[3]);    
  s_wire->begin();    
  s_wire->setClock(100000);    
  s_wire->setTimeout(50);                // endTransmission не виснет вечно    
}    

// ============================================================================  
// Детект и инициализация  
// ============================================================================  
static uint8_t detect_bosch(uint8_t addr) {  
  uint8_t id = 0;  
  if (!rd_n(addr, 0xD0, &id, 1)) return SENS_NONE;  
  if (id == 0x60) return SENS_BME280;  
  if (id == 0x58) return SENS_BMP280;  
  if (id == 0x55) return SENS_BMP180;  
  return SENS_NONE;  
}  
  
static bool aht20_present() {    
  s_wire->beginTransmission(s_aht_addr);    
  return s_wire->endTransmission() == 0;    
}    
  
static void bme_read_calib() {  
  uint8_t c[26];  
  if (!rd_n(s_bme_addr, 0x88, c, 26)) return;  
  dig_T1 = c[0] | (c[1] << 8);  
  dig_T2 = c[2] | (c[3] << 8);  dig_T3 = c[4] | (c[5] << 8);  
  dig_P1 = c[6] | (c[7] << 8);  
  dig_P2 = c[8] | (c[9] << 8);  dig_P3 = c[10] | (c[11] << 8);  
  dig_P4 = c[12] | (c[13] << 8); dig_P5 = c[14] | (c[15] << 8);  
  dig_P6 = c[16] | (c[17] << 8); dig_P7 = c[18] | (c[19] << 8);  
  dig_P8 = c[20] | (c[21] << 8); dig_P9 = c[22] | (c[23] << 8);  
  dig_H1 = c[25];  
  if (s_bme_kind == SENS_BME280) {  
    uint8_t h[7];  
    if (rd_n(s_bme_addr, 0xE1, h, 7)) {  
      dig_H2 = h[0] | (h[1] << 8);  
      dig_H3 = h[2];  
      dig_H4 = (h[3] << 4) | (h[4] & 0x0F);  
      dig_H5 = (h[5] << 4) | (h[4] >> 4);  
      dig_H6 = h[6];  
    }  
  }  
}  
  
uint8_t sensors_init() {    
  // Шина и пины — из таблицы устройств. Датчики могут сидеть на разных    
  // шинах: берём шину Bosch как основную; если AHT20 на другой —    
  // инициализируем её шину отдельно (упрощение: обе на одной — типичный случай).    
  const uint8_t* dev = (device_BM[0] == 1) ? device_BM      
                     : (device_AH[0] == 1) ? device_AH : nullptr;      
  s_dev = dev;   // для sensors_bus_restart() в замерах  
      
  // Топология и питание — ДО recovery: на ребуте pin_pwr_bm сброшен,    
  // датчики обесточены, тактировать SCL мёртвой шины бессмысленно    
  s_shared_with_rtc = (device_DS[0] == 1) && dev &&      
                      (device_DS[1] == dev[1]) &&      
                      (device_DS[2] == dev[2]) &&      
                      (device_DS[3] == dev[3]);      
  
led_set(100, 0, 0);

  sensors_power_on();

led_set(0, 100, 0);

  if (dev) {            
    s_wire = (dev[1] == 0) ? &Wire : &Wire1;          
    s_wire->end();                    // Wire уже поднят rtc_dev_init на 0/1 —  
                                      // без end() повторный begin() виснет  
    i2c_bus_recovery(dev[2], dev[3]);  
    s_wire->setSDA(dev[2]);          
    s_wire->setSCL(dev[3]);          
    s_wire->begin();          
    s_wire->setClock(100000);        
    s_wire->setTimeout(50);  
  } else {        
    s_wire = &Wire;  
    s_wire->setTimeout(50);      
  }  
  s_found = 0;      

led_set(100, 100, 0);


  // Bosch: адрес из device_BM, иначе перебор обоих    
  uint8_t bm_try[2]; uint8_t bm_n = 0;    
  if (device_BM[0] == 1) bm_try[bm_n++] = device_BM[4];    
  else { bm_try[bm_n++] = BME_ADDR_LOW; bm_try[bm_n++] = BME_ADDR_HIGH; }    
    
  for (uint8_t i = 0; i < bm_n; i++) {    
    uint8_t k = detect_bosch(bm_try[i]);    
    if (k != SENS_NONE) {    
      s_bme_addr = bm_try[i]; s_bme_kind = k;    
      s_found |= (1 << k);    
      bme_read_calib();    
      // Нормальный режим, oversampling x1    
      if (k == SENS_BME280) wr8(s_bme_addr, 0xF2, 0x01);   // ctrl_hum x1    
      wr8(s_bme_addr, 0xF4, 0x27);                        // ctrl_meas x1, normal    
      break;    
    }    
  }    
    
  // AHT20: адрес из device_AH, иначе дефолтный    
  if (device_AH[0] == 1) s_aht_addr = device_AH[4];    
  if (aht20_present()) {    
    s_found |= (1 << SENS_AHT20);    
    s_wire->beginTransmission(s_aht_addr);    
    s_wire->write(0xBE); s_wire->write(0x08); s_wire->write(0x00);    
    s_wire->endTransmission();    
    delay(10);    
  }    
  
  sensors_power_off();  
  
  rt.sensors_ready = (s_found != 0);  
  if (!rt.sensors_ready) diag_event(EV_SENSOR_ERROR, 0);  
  return s_found;  
}  
  
// ============================================================================  
// Питание  
// ============================================================================  
bool sensors_power_switchable() {  
  // Отсечка разрешена только при выделенном пине И отдельной шине  
  return (hw_cfg.pin_pwr_bm >= 0) && !s_shared_with_rtc;  
}  
  
void sensors_power_on() {    
  if (hw_cfg.pin_pwr_bm >= 0) {    
    pinMode(hw_cfg.pin_pwr_bm, OUTPUT);   // после ребута пин в input    
    digitalWrite(hw_cfg.pin_pwr_bm, HIGH);    
    delay(50);   // стабилизация по спецификации    
  }    
}    
  
void sensors_power_off() {  
  if (!sensors_power_switchable()) return;   // общая шина — не трогаем!  
  digitalWrite(hw_cfg.pin_pwr_bm, LOW);  
}  
  
// ============================================================================  
// Замеры  
// ============================================================================  
static bool bme_read(SensorData* d) {  
  uint8_t raw[8];  
  uint8_t n = (s_bme_kind == SENS_BME280) ? 8 : 6;  
  if (!rd_n(s_bme_addr, 0xF7, raw, n)) return false;  
  
  int32_t adc_T = ((int32_t)raw[3] << 12) | ((int32_t)raw[4] << 4) | (raw[5] >> 4);  
  int32_t adc_P = ((int32_t)raw[0] << 12) | ((int32_t)raw[1] << 4) | (raw[2] >> 4);  
  
  // Компенсация температуры (Bosch datasheet)  
  int32_t v1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * dig_T2) >> 11;  
  int32_t v2 = (((((adc_T >> 4) - dig_T1) * ((adc_T >> 4) - dig_T1)) >> 12)  
                * dig_T3) >> 14;  
  t_fine = v1 + v2;  
  d->temp_c = ((t_fine * 5 + 128) >> 8) / 100.0f;  
  
  // Компенсация давления → Па → гПа (упрощённая int64-версия Bosch)  
  int64_t p1 = t_fine - 128000;  
  int64_t p2 = p1 * p1 * (int64_t)dig_P6;  
  p2 += (p1 * (int64_t)dig_P5) << 17;  
  p2 += ((int64_t)dig_P4) << 35;  
  p1 = ((p1 * p1 * (int64_t)dig_P3) >> 8) + ((p1 * (int64_t)dig_P2) << 12);  
  p1 = (((((int64_t)1) << 47) + p1) * (int64_t)dig_P1) >> 33;  
  if (p1 == 0) return false;  
  int64_t p = 1048576 - adc_P;  
  p = (((p << 31) - p2) * 3125) / p1;  
  p1 = ((int64_t)dig_P9 * (p >> 13) * (p >> 13)) >> 25;  
  p2 = ((int64_t)dig_P8 * p) >> 19;  
  p = ((p + p1 + p2) >> 8) + ((int64_t)dig_P7 << 4);  
  d->press_hpa = (float)p / 25600.0f;  
  
  // Влажность — только BME280  
  if (s_bme_kind == SENS_BME280 && n == 8) {  
    int32_t adc_H = ((int32_t)raw[6] << 8) | raw[7];  
    int32_t v = t_fine - 76800;  
    v = (((((adc_H << 14) - ((int32_t)dig_H4 << 20)  
          - ((int32_t)dig_H5 * v)) + 16384) >> 15)  
        * (((((((v * dig_H6) >> 10)  
          * (((v * (int32_t)dig_H3) >> 11) + 32768)) >> 10) + 2097152)  
          * dig_H2 + 8192) >> 14));  
    v -= (((((v >> 15) * (v >> 15)) >> 7) * (int32_t)dig_H1) >> 4);  
    v = constrain(v, 0, 419430400);  
    d->humid_pct = (v >> 12) / 1024.0f;  
  }  
  return true;  
}  
  
static bool aht20_read(SensorData* d) {  
  s_wire->beginTransmission(s_aht_addr);
  s_wire->write(0xAC); s_wire->write(0x33); s_wire->write(0x00);  
  if (s_wire->endTransmission() != 0) return false;  
  delay(80);   // время измерения по даташиту  
  
  uint8_t b[6];  
  if (s_wire->requestFrom(s_aht_addr, (uint8_t)6) != 6) return false;
  for (uint8_t i = 0; i < 6; i++) b[i] = s_wire->read();  
  if (b[0] & 0x80) return false;   // busy  
  
  uint32_t rh = ((uint32_t)(b[1]) << 12) | ((uint32_t)b[2] << 4) | (b[3] >> 4);  
  uint32_t tt = (((uint32_t)(b[3] & 0x0F)) << 16) | ((uint32_t)b[4] << 8) | b[5];  
  d->humid_pct = rh * 100.0f / 1048576.0f;  
  d->temp_c    = tt * 200.0f / 1048576.0f - 50.0f;  
  return true;  
}  
  
bool sensors_measure(SensorData* out) {    
  if (!out || s_found == 0) return false;    
    
  // Wire1 занята Si5351 (TX_ACTIVE): sensors_bus_restart() увёл бы шину    
  // с пинов синтезатора → обрыв посылки. Замер пропускаем молча —    
  // климат не критичен на время передачи.    
  if (beacon_i2c_busy()) return false;    
    
  out->valid = false;    
  out->temp_c = NAN; out->press_hpa = NAN; out->humid_pct = NAN;    
  
  // Питание включаем всегда, если пин задан; ВЫключаем — только на выделенной шине  
  bool need_power = (hw_cfg.pin_pwr_bm >= 0);      
  if (need_power) sensors_power_on();      
    
  sensors_bus_restart();   // шина могла быть перепривязана другим устройством  
    
  bool ok = false;    
  if (s_bme_addr) {  
    SensorData b = {false, NAN, NAN, NAN};  
    if (bme_read(&b)) {  
      out->temp_c = b.temp_c;  
      out->press_hpa = b.press_hpa;  
      if (!isnan(b.humid_pct)) out->humid_pct = b.humid_pct;  
      ok = true;  
    }  
  }  
  if (s_found & (1 << SENS_AHT20)) {  
    SensorData a = {false, NAN, NAN, NAN};  
    if (aht20_read(&a)) {  
      if (isnan(out->temp_c)) out->temp_c = a.temp_c;  
      if (isnan(out->humid_pct)) out->humid_pct = a.humid_pct;  
      ok = true;  
    }  
  }  
  
  if (need_power) sensors_power_off();  
  
  out->valid = ok;  
  if (!ok) { diag_event(EV_SENSOR_ERROR, 1); }  
  return ok;  
}  
  
// ============================================================================  
// Телеметрия  
// ============================================================================  
void sensors_telemetry(const SensorData* d, char* buf, uint8_t buf_size) {  
  if (!d || !d->valid) {  
    snprintf(buf, buf_size, "CLIMATE_ERROR");  
    return;  
  }  
  char t[16] = "NA", p[16] = "NA", h[16] = "NA", tmp[12];    
  if (!isnan(d->temp_c))    { dtostrf(d->temp_c, 0, 1, tmp);              snprintf(t, sizeof(t), "%sC", tmp); }    
  if (!isnan(d->press_hpa)) { dtostrf(d->press_hpa * 0.75006f, 0, 1, tmp); snprintf(p, sizeof(p), "%sMM", tmp); }    
  if (!isnan(d->humid_pct)) { dtostrf(d->humid_pct, 0, 1, tmp);           snprintf(h, sizeof(h), "%s%%", tmp); }    
  snprintf(buf, buf_size, "T=%s P=%s H=%s", t, p, h);  
}  
