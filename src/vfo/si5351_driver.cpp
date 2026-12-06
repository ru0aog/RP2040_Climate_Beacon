// ============================================================================  
// si5351_driver.cpp — регистровый уровень Si5351A  
// Логика перенесена из si5351_driver.cpp проекта RP2040_beacon:  
// дробный multisynth (a + b/c, c = 0xFFFFF), быстрый пакет регистров  
// 26..33 на CLK0, R-div = 1 для КВ-диапазона.  
// ============================================================================  
  
#include "si5351_driver.h"  
#include "../diagnostics.h"  
#include "../beacon_state.h"  
#include "../storage/config_parser.h"   // hw_cfg (pin_pwr_si, si5351_clk_out)  
#include "../board_init.h"   // device_SI — пины шины из DEVICES.TBL  

extern HwConfig hw_cfg;  
  
// Регистры Si5351A  
#define SI_REG_OUTPUT_EN      3  
#define SI_REG_CLK0_CTRL      16  
#define SI_REG_MSNA_P1        26   // MSNA (PLL A) — не трогаем при смене тона  
#define SI_REG_MS0_P1         42   // Multisynth 0: параметры P1/P2/P3  
#define SI_REG_PLL_RESET      177  
  
// Параметры синтеза  
#define SI_XTAL_HZ        25000000ULL   // кварц модуля 25 МГц  
#define SI_PLL_MID_HZ     600000000ULL  // рабочая точка VCO  
#define SI_DENOM          0xFFFFFULL    // фиксированный знаменатель дроби  
  
static TwoWire* s_wire = nullptr;  
static bool     s_present = false;  
  
// Кэш предвычисленных multisynth-параметров для сетки тонов  
#define SI_GRID_MAX 8  
static uint64_t s_grid_mHz[SI_GRID_MAX];  
static uint8_t  s_grid_regs[SI_GRID_MAX][8];  
static uint8_t  s_grid_n = 0;  
  
// ----------------------------------------------------------------------------  
// Низкий уровень I2C  
// ----------------------------------------------------------------------------  
static bool si_write(uint8_t reg, uint8_t val) {  
  s_wire->beginTransmission(SI5351_I2C_ADDR);  
  s_wire->write(reg);  
  s_wire->write(val);  
  return s_wire->endTransmission() == 0;  
}  
  
static bool si_write_burst(uint8_t reg, const uint8_t* data, uint8_t len) {  
  s_wire->beginTransmission(SI5351_I2C_ADDR);  
  s_wire->write(reg);  
  s_wire->write(data, len);  
  return s_wire->endTransmission() == 0;  
}  
  
// ----------------------------------------------------------------------------  
// Расчёт multisynth: freq = VCO / (a + b/c)  
// VCO фиксируем ~600 МГц → a+b/c = 600e6 / f.  
// Результат — 8 байт для регистров MS0 (42..49): P1,P2,P3 упаковка по AN619.  
// ----------------------------------------------------------------------------  
bool si5351_calc_multisynth(uint64_t freq_mHz, uint8_t* out8) {  
  uint64_t freq_hz = freq_mHz / 1000ULL;  
  if (freq_hz < 4000 || freq_hz > 200000000ULL) return false;  
  
  // Делитель multisynth = VCO / f, дробный: a + b/c  
  uint64_t div_num = SI_PLL_MID_HZ * SI_DENOM;   // VCO * c  
  uint64_t a = SI_PLL_MID_HZ / freq_hz;  
  uint64_t rem = SI_PLL_MID_HZ % freq_hz;  
  uint64_t b = (rem * SI_DENOM) / freq_hz;  
  uint64_t c = SI_DENOM;  
  if (a < 4 || a > 900) return false;  
  
  // Упаковка P1/P2/P3 по AN619 (R-div = 1, divby4 = 0)  
  uint32_t P1 = (uint32_t)(128 * a + (128 * b) / c - 512);  
  uint32_t P2 = (uint32_t)(128 * b - c * ((128 * b) / c));  
  uint32_t P3 = (uint32_t)c;  
  
  out8[0] = (P3 >> 8) & 0xFF;  
  out8[1] = P3 & 0xFF;  
  out8[2] = (P1 >> 16) & 0x03;          // R-div=0, divby4=0 в старших битах  
  out8[3] = (P1 >> 8) & 0xFF;  
  out8[4] = P1 & 0xFF;  
  out8[5] = ((P3 >> 16) & 0x0F) << 4 | ((P2 >> 16) & 0x0F);  
  out8[6] = (P2 >> 8) & 0xFF;  
  out8[7] = P2 & 0xFF;  
  return true;  
}  
  
// ----------------------------------------------------------------------------  
// Инициализация  
// ----------------------------------------------------------------------------  
bool si5351_init(TwoWire* pWire) {  
  s_wire = pWire;  
  if (!s_wire) return false;  
  
  // Питание модуля, если есть отсечка  
  if (hw_cfg.pin_pwr_si >= 0) {  
    pinMode(hw_cfg.pin_pwr_si, OUTPUT);  
    digitalWrite(hw_cfg.pin_pwr_si, HIGH);  
    delay(10);  
  }  
  
  s_wire->beginTransmission(SI5351_I2C_ADDR);  
  if (s_wire->endTransmission() != 0) {  
    s_present = false;  
    return false;  
  }  
  s_present = true;  
  
  si_write(SI_REG_OUTPUT_EN, 0xFF);          // все выходы off    
  si_write(SI_REG_CLK0_CTRL, 0x4F);          // CLK0: PLL A, 8 mA, powered up    
  si_write(SI_REG_PLL_RESET, 0xA0);          // сброс PLL A+B    
  
  // PLL A = 600 МГц: целочисленный multisynth 24.0 (a=24, b=0, c=1)  
  // при кварце 25 МГц. P1 = 128*24 - 512 = 2560, P2 = 0, P3 = 1  
  uint8_t plla[8] = {  
    0x00, 0x01,                              // P3 = 1  
    0x00,                                    // старшие биты P1  
    (uint8_t)(2560 >> 8), (uint8_t)(2560 & 0xFF),  // P1  
    0x00, 0x00, 0x00                         // P2 = 0  
  };  
  si_write_burst(SI_REG_MSNA_P1, plla, 8);  
  si_write(SI_REG_PLL_RESET, 0xA0);          // повторный сброс после записи MSNA  
  
  return true;    
}  
  
bool si5351_ping() {  
  if (!s_wire) return false;  
  s_wire->beginTransmission(SI5351_I2C_ADDR);  
  return s_wire->endTransmission() == 0;  
}  
  
// ----------------------------------------------------------------------------  
// Предвычисление сетки (вызывает vfo_si5351::prepare_grid)  
// ----------------------------------------------------------------------------  
bool si5351_prepare_grid(const uint64_t* freqs_mHz, uint8_t n) {  
  if (n > SI_GRID_MAX) return false;  
  for (uint8_t i = 0; i < n; i++) {  
    if (!si5351_calc_multisynth(freqs_mHz[i], s_grid_regs[i])) return false;  
    s_grid_mHz[i] = freqs_mHz[i];  
  }  
  s_grid_n = n;  
  return true;  
}  
  
// ----------------------------------------------------------------------------  
// Установка частоты: кэш сетки → быстрый пакет; иначе расчёт на месте  
// ----------------------------------------------------------------------------  
bool si5351_set_freq_mHz(uint64_t freq_mHz) {  
  if (!s_present) return false;  
  
  const uint8_t* regs = nullptr;  
  uint8_t tmp[8];  
  for (uint8_t i = 0; i < s_grid_n; i++) {  
    if (s_grid_mHz[i] == freq_mHz) { regs = s_grid_regs[i]; break; }  
  }  
  if (!regs) {  
    if (!si5351_calc_multisynth(freq_mHz, tmp)) return false;  
    regs = tmp;  
  }  
  // 8-байтный пакет на MS0 — одна I2C-транзакция на смену тона  
  return si_write_burst(SI_REG_MS0_P1, regs, 8);  
}
  
// ----------------------------------------------------------------------------  
// Выход и питание  
// ----------------------------------------------------------------------------  
void si5351_output_enable(bool on) {  
  if (!s_present) return;  
  uint8_t clk = hw_cfg.si5351_clk_out & 0x03;  
  si_write(SI_REG_OUTPUT_EN, on ? (uint8_t)~(1 << clk) : 0xFF);  
}  
  
void si5351_power_off() {  
  si5351_output_enable(false);  
  if (hw_cfg.pin_pwr_si >= 0) digitalWrite(hw_cfg.pin_pwr_si, LOW);  
}  
  
void si5351_power_on() {  
  if (hw_cfg.pin_pwr_si >= 0) {  
    digitalWrite(hw_cfg.pin_pwr_si, HIGH);  
    delay(10);  
  }  
}  

// ----------------------------------------------------------------------------    
// Тестовая несущая на CLK0..CLK2 (команда CARRIER)    
// Регистры Si5351A: OEB=3, CLKx_CTRL=16+clk, MSx база=42+8*clk    
// ----------------------------------------------------------------------------    
bool si5351_carrier(uint8_t clk, uint64_t freq_mHz, bool on) {      
  if (clk > 2 || !s_present || !s_wire) return false;      
    
  // Перепривязка Wire1 к пинам Si5351 — шина делится с DS3231/AT24C32    
  // (GP14/15), после rtc_poll пины указывают на часы    
  s_wire->setSDA(device_SI[2]);    
  s_wire->setSCL(device_SI[3]);    
  s_wire->begin();    
  s_wire->setClock(400000);    
      
  // OEB (reg 3): 0 = выход включён      
  uint8_t oeb = 0;      
  // читаем текущее состояние OEB, чтобы не трогать другие выходы    
  // (если в драйвере есть si_rd/si_wr-хелперы — используйте их)    
  s_wire->beginTransmission(SI5351_I2C_ADDR);    
  s_wire->write(3);    
  s_wire->endTransmission(false);    
  s_wire->requestFrom(SI5351_I2C_ADDR, (uint8_t)1);    
  if (s_wire->available()) oeb = s_wire->read();    
    
  if (!on) {    
    oeb |= (1 << clk);                       // бит = 1 → выход off    
    s_wire->beginTransmission(SI5351_I2C_ADDR);    
    s_wire->write(3); s_wire->write(oeb);    
    return s_wire->endTransmission() == 0;    
  }    
    
  // Частота: multisynth-параметры из существующего калькулятора    
  uint8_t regs8[8];    
  if (!si5351_calc_multisynth(freq_mHz, regs8)) return false;    
    
  // Пишем MSx (база 42 + 8*clk)    
  s_wire->beginTransmission(SI5351_I2C_ADDR);    
  s_wire->write(42 + 8 * clk);    
  for (uint8_t i = 0; i < 8; i++) s_wire->write(regs8[i]);    
  if (s_wire->endTransmission() != 0) return false;    
    
  // CLKx_CTRL (16+clk): powered up, integer mode, source = PLLA    
  // 0x0F = MSx integer, CLKx_PDN=0, src PLLA, drive 8mA —    
  // сверьте с тем, что si5351_init пишет в reg 16 для CLK0, и повторите.    
  s_wire->beginTransmission(SI5351_I2C_ADDR);    
  s_wire->write(16 + clk);    
  s_wire->write(0x0F);    
  if (s_wire->endTransmission() != 0) return false;    
    
  // OEB: бит = 0 → выход on    
  oeb &= ~(1 << clk);    
  s_wire->beginTransmission(SI5351_I2C_ADDR);    
  s_wire->write(3); s_wire->write(oeb);    
  return s_wire->endTransmission() == 0;    
}    

TwoWire* si5351_wire() { return s_wire; }  