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
// Параметры синтеза  
#define SI_XTAL_HZ        25000000ULL   // кварц модуля 25 МГц  
#define SI_PLL_MID_HZ     600000000ULL  // рабочая точка VCO (дефолт)  
#define SI_PLL_MIN_HZ     600000000ULL  // диапазон VCO по даташиту  
#define SI_PLL_MAX_HZ     900000000ULL  
#define SI_DENOM          0xFFFFFULL    // фиксированный знаменатель дроби  
  
// Текущий VCO — меняется автотюном в prepare_grid  
static uint64_t s_vco_hz = SI_PLL_MID_HZ;  
  
static TwoWire* s_wire = nullptr;  
static bool     s_present = false;
static uint8_t  s_oeb_shadow = 0xFF;   // теневой OEB: 1 = выход off  
  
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

// Привязка шины к пинам Si5351 — работает для Wire0 и Wire1:  
// s_wire тот, что передан в si5351_init; пины — из DEVICES.TBL.  
// Вызывать перед ЛЮБОЙ транзакцией, если шина делится с другими  
// устройствами (RTC/AT24C32 могли перепривязать её на свои пины).  
static void si_bus_claim() {  
  if (!s_wire || device_SI[0] != 1) return;  
  s_wire->end();  
  s_wire->setSDA(device_SI[2]);  
  s_wire->setSCL(device_SI[3]);  
  s_wire->begin();  
  s_wire->setClock(400000);  
}  

// ----------------------------------------------------------------------------  
// Расчёт multisynth: freq = VCO / (a + b/c)  
// VCO фиксируем ~600 МГц → a+b/c = 600e6 / f.  
// Результат — 8 байт для регистров MS0 (42..49): P1,P2,P3 упаковка по AN619.  
// ----------------------------------------------------------------------------  
// Упаковка a + b/c в 8 байт P1/P2/P3 по AN619 (общая для MS и PLL)  
static void si_pack_div(uint64_t a, uint64_t b, uint64_t c, uint8_t* out8) {  
  uint32_t P1 = (uint32_t)(128 * a + (128 * b) / c - 512);  
  uint32_t P2 = (uint32_t)(128 * b - c * ((128 * b) / c));  
  uint32_t P3 = (uint32_t)c;  
  out8[0] = (P3 >> 8) & 0xFF;  
  out8[1] = P3 & 0xFF;  
  out8[2] = (P1 >> 16) & 0x03;  
  out8[3] = (P1 >> 8) & 0xFF;  
  out8[4] = P1 & 0xFF;  
  out8[5] = ((P3 >> 16) & 0x0F) << 4 | ((P2 >> 16) & 0x0F);  
  out8[6] = (P2 >> 8) & 0xFF;  
  out8[7] = P2 & 0xFF;  
}  
  
// MS-делитель для заданного VCO  
static bool si_calc_ms(uint64_t vco_hz, uint64_t freq_hz, uint8_t* out8) {  
  if (freq_hz < 4000 || freq_hz > 200000000ULL) return false;  
  uint64_t a = vco_hz / freq_hz;  
  uint64_t b = ((vco_hz % freq_hz) * SI_DENOM) / freq_hz;  
  if (a < 4 || a > 900) return false;  
  si_pack_div(a, b, SI_DENOM, out8);  
  return true;  
}  
  
bool si5351_calc_multisynth(uint64_t freq_mHz, uint8_t* out8) {    
  return si_calc_ms(s_vco_hz, freq_mHz / 1000ULL, out8);    
}


// ----------------------------------------------------------------------------  
// Инициализация  
// ----------------------------------------------------------------------------  
bool si5351_init(TwoWire* pWire) {    
  s_wire = pWire;    
  if (!s_wire) return false;    
  si_bus_claim();          // шина могла быть перепривязана RTC до init    
    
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
  si_write(SI_REG_CLK0_CTRL, 0x0F);          // CLK0: PLL A, 8 mA, fractional MS      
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
  s_oeb_shadow = 0xFF;                       // тень = реальность после init    
  s_vco_hz = SI_PLL_MID_HZ;                  // VCO = 600 МГц, как записано в PLLA    
    
  return true;      
}    
  
bool si5351_ping() {    
  if (!s_wire) return false;    
  si_bus_claim();          // шина могла быть перепривязана RTC    
  s_wire->beginTransmission(SI5351_I2C_ADDR);    
  return s_wire->endTransmission() == 0;    
}    
  
// ----------------------------------------------------------------------------  
// Предвычисление сетки (вызывает vfo_si5351::prepare_grid)  
// ----------------------------------------------------------------------------  

// ----------------------------------------------------------------------------    
// Автотюн VCO: центральный тон сетки — целочисленный делитель (якорь),    
// остальные — минимальная дробность. Перебор чётных D0: VCO = f_anchor * D0    
// в диапазоне 600..900 МГц; метрика — макс. дробная часть остальных делителей.    
// ----------------------------------------------------------------------------    
static bool si5351_tune_pll(const uint64_t* freqs_mHz, uint8_t n) {  
  uint8_t anchor = n / 2;                       // центральный тон  
  uint64_t f0 = freqs_mHz[anchor] / 1000ULL;  
  if (!f0) return false;  
  
  uint64_t best_vco = 0;  
  double   best_err = 1e9;  
  
  for (uint64_t d = 4; d <= 900; d += 2) {      // чётные — минимальный джиттер  
    uint64_t vco = f0 * d;  
    if (vco < SI_PLL_MIN_HZ || vco > SI_PLL_MAX_HZ) continue;  
  
    double worst = 0;  
    for (uint8_t i = 0; i < n; i++) {  
      if (i == anchor) continue;  
      uint64_t fi = freqs_mHz[i] / 1000ULL;  
      if (!fi) return false;  
      double di = (double)vco / (double)fi;  
      double frac = di - floor(di + 0.5);       // расстояние до integer  
      if (frac < 0) frac = -frac;  
      if (frac > worst) worst = frac;  
    }  
    if (worst < best_err) { best_err = worst; best_vco = vco; }  
  }  
  if (!best_vco) return false;  
  
  // PLL A = best_vco: feedback-делитель = VCO / XTAL, дробный a + b/c  
  uint64_t a = best_vco / SI_XTAL_HZ;  
  uint64_t b = ((best_vco % SI_XTAL_HZ) * SI_DENOM) / SI_XTAL_HZ;  
  uint8_t plla[8];  
  si_pack_div(a, b, SI_DENOM, plla);  
  if (!si_write_burst(SI_REG_MSNA_P1, plla, 8)) return false;  
  if (!si_write(SI_REG_PLL_RESET, 0xA0)) return false;   // PLLA reset  
  
  s_vco_hz = best_vco;  
  Serial.printf("[PLL] anchor=%u D=%llu vco=%llu Hz worst_frac=%ld ppm\n",
                anchor, (unsigned long long)(best_vco / f0),
                (unsigned long long)best_vco, (long)(best_err * 1e6));
  return true;  
}  

bool si5351_prepare_grid(const uint64_t* freqs_mHz, uint8_t n) {    
  if (n > SI_GRID_MAX || n == 0 || !s_present) return false;    
  si_bus_claim();    
  if (!si5351_tune_pll(freqs_mHz, n)) return false;   // VCO под сетку    
  for (uint8_t i = 0; i < n; i++) {  
    if (!si_calc_ms(s_vco_hz, freqs_mHz[i] / 1000ULL, s_grid_regs[i]))  
      return false;  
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
  si_bus_claim();    
    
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
  si_bus_claim();    
  uint8_t clk = hw_cfg.si5351_clk_out & 0x03;      
  s_oeb_shadow = on ? (uint8_t)~(1 << clk) : 0xFF;    
  si_write(SI_REG_OUTPUT_EN, s_oeb_shadow);    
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
  // После реального power-cycle чип теряет PLL/MS/OEB —    
  // восстанавливаем минимум: выходы off, CLK0_CTRL, PLLA = s_vco_hz.    
  if (!s_present || !s_wire) return;    
  si_bus_claim();    
  s_oeb_shadow = 0xFF;    
  si_write(SI_REG_OUTPUT_EN, s_oeb_shadow);    
  si_write(SI_REG_CLK0_CTRL, 0x0F);    // fractional MS — как в init/carrier    
  uint64_t a = s_vco_hz / SI_XTAL_HZ;    
  uint64_t b = ((s_vco_hz % SI_XTAL_HZ) * SI_DENOM) / SI_XTAL_HZ;    
  uint8_t plla[8];    
  si_pack_div(a, b, SI_DENOM, plla);    
  si_write_burst(SI_REG_MSNA_P1, plla, 8);    
  si_write(SI_REG_PLL_RESET, 0xA0);    
}    

// ----------------------------------------------------------------------------    
// Тестовая несущая на CLK0..CLK2 (команда CARRIER)    
// Регистры Si5351A: OEB=3, CLKx_CTRL=16+clk, MSx база=42+8*clk    
// ----------------------------------------------------------------------------    
bool si5351_carrier(uint8_t clk, uint64_t freq_mHz, bool on) {        
  if (clk > 2 || !s_present || !s_wire) return false;        
  si_bus_claim();      
        
  // OEB не читаем из чипа — requestFrom на разделённой шине виснет; по тени      
  if (!on) {             
    s_oeb_shadow |= (1 << clk);              // бит = 1 → выход off        
    return si_write(SI_REG_OUTPUT_EN, s_oeb_shadow);        
  }    
      
  // Частота: multisynth-параметры из существующего калькулятора      
  uint8_t regs8[8];      
  if (!si5351_calc_multisynth(freq_mHz, regs8)) return false;      
      
  // Пишем MSx (база 42 + 8*clk)      
  if (!si_write_burst(SI_REG_MS0_P1 + 8 * clk, regs8, 8)) return false;      
      
  // CLKx_CTRL (16+clk): 0x0F = powered up, MSx FRACTIONAL (INT=0),      
  // src PLLA, drive 8 mA. 0x4F включал бы integer-режим — дробная      
  // часть делителя отбрасывается, частота уезжает (145 МГц → ~79).      
  if (!si_write(SI_REG_CLK0_CTRL + clk, 0x0F)) return false;        
      
  // OEB: бит = 0 → выход on        
  s_oeb_shadow &= ~(1 << clk);        
  return si_write(SI_REG_OUTPUT_EN, s_oeb_shadow);     
}      

// Фактический VCO после автотюна — для калибровки XOSC_PPB и диагностики    
uint64_t si5351_vco_hz() { return s_vco_hz; }    

TwoWire* si5351_wire() { return s_wire; }  