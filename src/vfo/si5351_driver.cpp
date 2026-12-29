// ============================================================================  
// src/vfo/si5351_driver.cpp — регистровый уровень Si5351A    
// Три режима сетки JTTY (автовыбор в prepare_grid):    
//   <=30 МГц:    integer-MS — целый чётный делитель MS0 (+R-div на НЧ),    
//                тоны через PLLA без reset  
//   30–110 МГц:  статичный PLL + динамический дробный MS (a>=8).    
//   110–146.6:   PLL-per-tone — целый MS0 (d=6), тоны через PLLA без reset.    
// Переключение PLLA без PLL_RESET: скачки VCO малы, петля дотягивает плавно 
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
#define SI_XTAL_DEF_HZ    25000000ULL   // кварц модуля по умолчанию 25 МГц  
#define SI_PLL_MID_HZ     600000000ULL  // рабочая точка VCO (дефолт)  

// Эффективная частота кварца Si5351 в миллигерцах с учётом [SI5351_XTAL] и [SI5351_PPB]
// (полностью независима от коррекции [XOSC_PPB] микроконтроллера RP2040).
static uint64_t si_xtal_mHz(void) {
  uint64_t base_hz = (hw_cfg.si5351_xtal_hz >= 20000000UL && hw_cfg.si5351_xtal_hz <= 30000000UL)
                     ? (uint64_t)hw_cfg.si5351_xtal_hz : SI_XTAL_DEF_HZ;
  uint64_t base_mHz = base_hz * 1000ULL;
  int64_t ppb = (int64_t)constrain(hw_cfg.si5351_corr_ppb, -100000, 100000);
  int64_t delta_mHz = ((int64_t)base_mHz * ppb) / 1000000000LL;
  return (uint64_t)((int64_t)base_mHz + delta_mHz);
}

#define SI_PLL_MIN_HZ     600000000ULL  // штатный минимум по даташиту    
#define SI_PLL_MIN_EXP_HZ 400000000ULL  // экспериментальный низ (GSSx11: 400–600)    
#define SI_PLL_MAX_HZ     880000000ULL  // абсолютный предел (DIVBY4 до 220 МГц)  
#define SI_PLL_WORK_MAX_HZ 880000000ULL // рабочий потолок автотюна
#define SI_REG_SYS_STATUS   0           // бит 5 = LOL_A (loss of lock PLLA)  
#define SI_DENOM          0xFFFFFULL    // фиксированный знаменатель дроби    
#define SI_SPUR_MIN_HZ    8000ULL       // мин. отстройка спура f/q, Гц.  
                                      // Ниже — спур в полосе приёмника.  
                                      // Подобрать по измерению (5..10 кГц).  
  
// Текущий VCO в мГц — меняется автотюном в prepare_grid    
static uint64_t s_vco_mHz = SI_PLL_MID_HZ * 1000ULL;    
// Фактические регистры PLLA — для восстановления в power_on    
static uint8_t  s_pll_regs[8] = {0x00,0x01,0x00,0x0A,0x00,0x00,0x00,0x00};    
  
static TwoWire* s_wire = nullptr;  
static bool     s_present = false;
static uint8_t  s_oeb_shadow = 0xFF;  
static bool     s_divby4[3]  = {false, false, false};  // clk был в DIVBY4  
static uint8_t  s_clk_ctrl[3] = {0x0F, 0x0F, 0x0F};    // тень CLKx_CTRL  
  
// Кэш предвычисленных multisynth-параметров для сетки тонов  
#define SI_GRID_MAX 180  // до 180 тонов (MFSK — до 33, SSTV — 177)
static uint64_t s_grid_mHz[SI_GRID_MAX];  
static uint8_t  s_grid_regs[SI_GRID_MAX][8];    
static uint8_t  s_grid_n = 0;      
static uint64_t s_grid_tol_mHz = 500;   // допуск прохода, выбранного tune_pll      
static bool     s_grid_pll = false;     // сетка в режиме PLL-per-tone:  
                                        // s_grid_regs = коэффициенты PLLA,  
                                        // MS0 фиксирован целым s_grid_div  
static uint16_t s_grid_div = 0;         // целый делитель MS0 в PLL-per-tone (до 900)  
static uint8_t  s_grid_rdiv = 0;        // R-divider MS0 (0..7 → ÷2^r), integer-MS на НЧ    
static uint64_t s_grid_vco_mHz[SI_GRID_MAX];  // фактический VCO тона (PLL-per-tone)      
static uint64_t s_tune_min_off = ~0ULL;       // min_off лучшего кандидата tune_pll:  
                                            // ~0 — дробных MS нет (идеально),  
                                            // <2 кГц — спур в полосе приёмника  
  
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
  
// Чтение регистра: безопасно, пока шина захвачена (beacon_i2c_busy).  
// Вне TX чужие устройства могли перепривязать пины — вызывать после si_bus_claim.  
static bool si_read(uint8_t reg, uint8_t* val) {  
  s_wire->beginTransmission(SI5351_I2C_ADDR);  
  s_wire->write(reg);  
  if (s_wire->endTransmission(false) != 0) return false;   // repeated start  
  if (s_wire->requestFrom(SI5351_I2C_ADDR, (uint8_t)1) != 1) return false;  
  *val = s_wire->read();  
  return true;  
}  
  
// Дамп len регистров подряд начиная с base — hex-строкой  
static void si_dump_regs(const char* tag, uint8_t base, uint8_t len) {  
  Serial.printf("[DUMP] %s regs %u..%u:", tag, base, base + len - 1);  
  for (uint8_t i = 0; i < len; i++) {  
    uint8_t v;  
    if (si_read(base + i, &v)) Serial.printf(" %02X", v);  
    else                     Serial.printf(" ??");  
  }  
  Serial.println();  
}  
  
// SYS_STATUS (reg 0): SYS_INT=7 LOL_B=6 LOL_A=5 LOS_XTAL=4 LOS_CLKIN=3 REVID=1:0  
static void si_print_status(const char* tag) {  
  uint8_t st;  
  if (!si_read(0, &st)) { Serial.printf("[SI] %s: status read FAIL\n", tag); return; }  
  Serial.printf("[SI] %s: status=0x%02X int=%u lol_b=%u lol_a=%u los_xtal=%u los_clkin=%u rev=%u\n",  
                tag, st,  
                (st >> 7) & 1, (st >> 6) & 1, (st >> 5) & 1,  
                (st >> 4) & 1, (st >> 3) & 1, st & 3);  
}  
  
// Ожидание захвата PLLA: опрос LOL_A до ~20 мс.  
// LOL_A=1 сразу после reset — норма; важно, что он снимается.  
static bool si_pll_wait_lock(const char* tag) {  
  for (uint8_t i = 0; i < 40; i++) {  
    uint8_t st;  
    if (!si_read(0, &st)) { Serial.printf("[PLL] %s: status read FAIL\n", tag); return false; }  
    if (!(st & 0x20)) {   // LOL_A = 0 — захвачен  
      Serial.printf("[PLL] %s: LOCKED after %u polls (status=0x%02X)\n", tag, i + 1, st);  
      return true;  
    }  
    delayMicroseconds(500);  
  }  
  Serial.printf("[PLL] %s: LOL_A=1 — НЕТ ЗАХВАТА за 20 ms\n", tag);    
  si_print_status(tag);    
  return false;    
}    

// Тихий вариант для PLL-per-tone: опрос LOL_A до ~5 мс без Serial.  
// Захват измерен <1 мс; 5 мс — запас, в слот 32 мс влезает.  
static bool si_pll_wait_lock_quiet(void) {  
  for (uint8_t i = 0; i < 20; i++) {  
    uint8_t st;  
    if (!si_read(0, &st)) return false;  
    if (!(st & 0x20)) return true;      // LOL_A = 0 — захвачен  
    delayMicroseconds(250);  
  }  
  return false;  
}  

// Диагностика захвата PLLA после reset: LOL_A=1 — петля не удерживает    
// VCO (на спектре — шумный горб вместо несущей). Не отказ: вызывающий  
// код решает, критично ли это; печать — всегда.  
static void si_pll_check_lock(const char* tag) {  
  uint8_t st;  
  if (si_read(SI_REG_SYS_STATUS, &st) && (st & 0x20))  
    Serial.printf("[%s] LOL_A=1 — PLL не захвачен (vco=%llu Hz)\n",  
                  tag, (unsigned long long)(s_vco_mHz / 1000ULL));  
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
  
// Наилучшая рациональная аппроксимация делителя a + p/q:    
// цепная дробь r/f, перебор конвергентов и полуконвергентов —    
// минимальный СОКРАЩЁННЫЙ знаменатель q при |f_fact - f| <= tol.    
// Все частоты в мГц (точность без double). q — уже сокращённый    
// (конвергенты взаимно просты), именно он задаёт период дробного    
// шаблона и отстройку спура ~f/q.    
static bool si_best_frac(uint64_t vco, uint64_t f, uint64_t tol,    
                         uint64_t* pa, uint64_t* pp, uint64_t* pq) {    
  uint64_t a = vco / f;      
  if (a < 4 || a > 900) return false;      
  uint64_t r = vco - a * f;      
  if (r == 0) { *pa = a; *pp = 0; *pq = 1; return true; }      
  // Целочисленный делитель в допуске — лучший случай (q=1, спуров нет).  
  // Точная проверка без деления: |vco - f*a| <= tol*a  
  {  
    uint64_t lhs = (vco > f * a) ? vco - f * a : f * a - vco;  
    if (lhs <= tol * a) { *pa = a; *pp = 0; *pq = 1; return true; }  
  }  
    
  const uint64_t QMAX = 0xFFFFF;    
  uint64_t n = f, d = r;                 // Euclid: a_k = n/d    
  uint64_t pm2 = 1, qm2 = 0;             // p_{-1}, q_{-1}    
  uint64_t pm1 = 0, qm1 = 1;             // p_0 = 0, q_0 = 1 (a0 = 0)    
    
  while (d) {    
    uint64_t ak = n / d;    
    uint64_t rem = n - ak * d; n = d; d = rem;    
    
    // Полуконвергенты t=1..ak: ошибка монотонна по t — бинарный поиск      
    // минимального t (минимального q), удовлетворяющего допуску.      
    // Иначе при ak ~ 1e6 перебор занимал бы миллионы итераций на тон.      
    uint64_t lo = 1, hi = ak, t_best = 0;      
    while (lo <= hi) {      
      uint64_t t = lo + (hi - lo) / 2;      
      uint64_t p = pm2 + t * pm1;      
      uint64_t q = qm2 + t * qm1;      
      if (q > QMAX) { hi = t - 1; continue; }      
      // Точная проверка: |vco*q - f*(a*q+p)| <= tol*(a*q+p).  
      // Деление (vco*q)/(a*q+p) округляет вниз до 1 мГц и теряет  
      // точность допуска 500 мГц — сравниваем рационально.  
      uint64_t den = a * q + p;  
      uint64_t lhs = (vco * q > f * den) ? vco * q - f * den : f * den - vco * q;  
      if (lhs <= tol * den) { t_best = t; hi = t - 1; }  // точность есть — ищем меньший q  
      else                  { lo = t + 1; }              // мало точности — q больше     
    }      
    if (t_best) {    
      // t_best — минимальный t в допуске (минимальный q). Но спур ~f/q:  
      // больший q = слабее спур, пока отстройка f/q >= SI_SPUR_MIN_HZ.  
      // Берём максимальный t с q <= f_hz/SI_SPUR_MIN_HZ (и <= QMAX).  
      // Если такого нет — fallback на t_best (допуск важнее отстройки).  
      uint64_t t = t_best;  
      uint64_t f_hz = f / 1000ULL;  
      if (qm1 && f_hz >= SI_SPUR_MIN_HZ) {  
        uint64_t q_cap = f_hz / SI_SPUR_MIN_HZ;  
        if (q_cap > QMAX) q_cap = QMAX;  
        if (q_cap > qm2) {  
          uint64_t t_cap = (q_cap - qm2) / qm1;  
          if (t_cap > ak) t_cap = ak;  
          if (t_cap > t) t = t_cap;  
        }  
      }  
      uint64_t p = pm2 + t * pm1;    
      uint64_t q = qm2 + t * qm1;    
      if (p == q) { p = 0; q = 1; ++a; }   // p/q=1 → a+1, иначе спур f/q=f    
      *pa = a; *pp = p; *pq = q;    
      return true;    
    }        
    uint64_t pk = pm2 + ak * pm1;    
    uint64_t qk = qm2 + ak * qm1;    
    pm2 = pm1; qm2 = qm1; pm1 = pk; qm1 = qk;    
    if (qm1 > QMAX) break;    
  }    
  return false;   // точность недостижима при q <= 0xFFFFF    
}    
    
// MS-делитель для заданного VCO; все частоты в мГц; tol_mHz — допуск на тон      
static bool si_calc_ms(uint64_t vco_mHz, uint64_t freq_mHz,      
                       uint64_t tol_mHz, uint8_t* out8, uint64_t* out_q) {      
  if (freq_mHz < 4000000ULL) return false;        
  uint64_t a, p, q;        
  if (!si_best_frac(vco_mHz, freq_mHz, tol_mHz, &a, &p, &q)) {    
    Serial.printf("[MS] FAIL: f=%llu mHz vco=%llu mHz tol=%llu — "    
                  "нет дроби в допуске\n",    
                  (unsigned long long)freq_mHz,    
                  (unsigned long long)vco_mHz,    
                  (unsigned long long)tol_mHz);    
    return false;    
  }        
  // Дробный MS при a<8 нестабилен (подтверждено на железе: a=6 frac →  
  // широкополосный шум, a=8 frac → чистый тон). Целый делитель (p=0)  
  // при a>=4 работает — CARRIER 145.8 МГц с a=6 int чист.  
  if (p != 0 && a < 8) {  
    Serial.printf("[MS] FAIL: f=%llu a=%llu p/q=%llu/%llu — "  
                  "дробный MS при a<8\n",  
                  (unsigned long long)(freq_mHz / 1000ULL),  
                  (unsigned long long)a,  
                  (unsigned long long)p, (unsigned long long)q);  
    return false;  
  }  
  si_pack_div(a, p, q, out8);        
  if (out_q) *out_q = q;        
  // err в мГц без деления: (vco*q - f*(a*q+p)) / (a*q+p)  
  uint64_t den = a * q + p;  
  bool neg = vco_mHz * q < freq_mHz * den;  
  uint64_t num = neg ? freq_mHz * den - vco_mHz * q : vco_mHz * q - freq_mHz * den;  
  long err = (long)(num / den);  
  if (neg) err = -err;  
  Serial.printf("[MS] f=%llu a=%llu p/q=%llu/%llu spur~%llu Hz err=%ld mHz\n",      
                (unsigned long long)(freq_mHz / 1000ULL), (unsigned long long)a,      
                (unsigned long long)p, (unsigned long long)q,      
                (unsigned long long)(q ? (freq_mHz / 1000ULL) / q : 0), err);      
  return true;      
}      
      
bool si5351_calc_multisynth(uint64_t freq_mHz, uint8_t* out8) {        
  if (si_calc_ms(s_vco_mHz, freq_mHz, 0, out8, nullptr)) return true;  // точно        
  // Точная дробь при q<=0xFFFFF недостижима — старый режим:        
  // Fallback: фиксированный знаменатель, ошибка < 1 Гц, спур близко к тону.  
  // Правило a>=8 для дробного действует и здесь — иначе fallback обходил  
  // бы запрет из si_calc_ms (b почти всегда != 0 при c=0xFFFFF).  
  uint64_t f = freq_mHz / 1000ULL;          
  uint64_t vco = s_vco_mHz / 1000ULL;          
  uint64_t a = vco / f;          
  uint64_t b = ((vco % f) * SI_DENOM) / f;          
  if (a < 4 || a > 900) return false;          
  if (b != 0 && a < 8) {  
    Serial.printf("[MS] FAIL: f=%llu a=%llu fallback — дробный MS при a<8\n",  
                  (unsigned long long)f, (unsigned long long)a);  
    return false;  
  }  
  si_pack_div(a, b, SI_DENOM, out8);          
  return true;          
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
  
  if (!si_write(SI_REG_OUTPUT_EN, 0xFF))  { s_present = false; return false; }  
  if (!si_write(SI_REG_CLK0_CTRL, 0x0F))  { s_present = false; return false; }  
  if (!si_write(SI_REG_PLL_RESET, 0xA0))  { s_present = false; return false; }    
  
  // PLL A ≈ 600 МГц под фактический кварц [SI5351_XTAL] (25 или 27 МГц) и [SI5351_PPB]
  const uint64_t XT = si_xtal_mHz();
  const uint64_t vt = SI_PLL_MID_HZ * 1000ULL;
  uint64_t pa = vt / XT;
  uint64_t pb = ((vt % XT) * SI_DENOM + XT / 2) / XT;
  if (pb >= SI_DENOM) { ++pa; pb = 0; }
  uint8_t plla[8];
  si_pack_div(pa, pb, SI_DENOM, plla);
  if (!si_write_burst(SI_REG_MSNA_P1, plla, 8)) { s_present = false; return false; }    
  memcpy(s_pll_regs, plla, 8);               // тень — только после успешной записи    
  if (!si_write(SI_REG_PLL_RESET, 0xA0))      { s_present = false; return false; }    
  s_oeb_shadow = 0xFF;                       // тень = реальность после init      
  s_vco_mHz = (pa * SI_DENOM + pb) * XT / SI_DENOM;
  s_divby4[0] = s_divby4[1] = s_divby4[2] = false;    
  s_clk_ctrl[0] = s_clk_ctrl[1] = s_clk_ctrl[2] = 0x0F;  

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
// остальные — минимальный сокращённый знаменатель q (спур ~f/q).      
// Перебор чётных D0: VCO = f_anchor * D0 в диапазоне 600..880 МГц;      
// скоринг — точный якорь приоритетно, затем max min(f_i/q_i).      
// ----------------------------------------------------------------------------      
static bool si5351_tune_pll(const uint64_t* freqs_mHz, uint8_t n,  
                            uint64_t tol_mHz) {  
  // Якорь — ВЕРХНИЙ тон сетки: vco = f_max*D гарантирует a>=D>=6      
  // для всех тонов ниже. Центральный якорь (n/2) на УКВ ломался:      
  // при D=6 тоны выше якоря требовали a<6 → все кандидаты отбрасывались.      
  uint8_t anchor = n - 1;      
  uint64_t f0 = freqs_mHz[anchor];              // мГц      
  if (!f0) return false;        
  const uint64_t TOL = tol_mHz;                 // допуск на тон, мГц          
  s_grid_tol_mHz = tol_mHz;                     // prepare_grid считает тоны по нему          
  const uint64_t XT = si_xtal_mHz();            // кварц в мГц с учётом SI5351_XTAL и SI5351_PPB
  uint64_t best_vco = 0, best_d = 0;        
  uint64_t best_aerr = ~0ULL;          // ошибка якоря, мГц — первичный ключ        
  double   best_pll_spur = -1;         // отстройка спура PLLA, Гц        
  bool     best_pass = false;          // кандидат прошёл SPUR_MIN  
  uint64_t best_min_q = 0, best_min_off = 0;  // худшие q и f/q по дробным MS  
          
  for (uint64_t d = 6; d <= 900; d += 2) {   // a>=6 — ниже дробный MS нестабилен  
    uint64_t vco_t = f0 * d;                    // целевой VCO, мГц            
    if (vco_t < SI_PLL_MIN_EXP_HZ * 1000ULL ||  // низ расширен до 400 МГц        
        vco_t > SI_PLL_WORK_MAX_HZ * 1000ULL) continue;  // >860 МГц — LOL  
        
    // Два кандидата на каждый d:      
    //  [0] vco_t — якорь точный (integer-делитель d);      
    //  [1] ближайший кратный кварцу — целый PLL (pb=0), спуров PLLA нет.      
    //      Якорь при этом дробный, но si_best_frac подберёт малый q.      
    //      Рваный тон был именно от дробного PLLA (спур ~23 Гц от      
    //      несущей — в звуковом диапазоне, слышно на всех тонах).      
    uint64_t cand[2] = { vco_t, ((vco_t + XT / 2) / XT) * XT };      
    for (uint8_t ci = 0; ci < 2; ci++) {      
      uint64_t vt = cand[ci];        
      if (vt < SI_PLL_MIN_EXP_HZ * 1000ULL ||        
          vt > SI_PLL_WORK_MAX_HZ * 1000ULL) continue;        
    
      // ФАКТИЧЕСКИЙ VCO из коэффициентов PLLA (c = 0xFFFFF);          
      // pb — округление к ближайшему, иначе систематический сдвиг вниз          
      uint64_t pa = vt / XT;    
      uint64_t pb = ((vt % XT) * SI_DENOM + XT / 2) / XT;    
      if (pb >= SI_DENOM) { ++pa; pb = 0; }   // перенос, не кламп    
      uint64_t vco = XT * pa + (XT * pb) / SI_DENOM;    
    
      // Спур PLLA: q_pll — сокращённый знаменатель pb/0xFFFFF,    
      // отстройка ~ XT/q_pll. pb=0 → целый PLL, спуров нет (1e18).    
      uint64_t g = pb, h = SI_DENOM;    
      while (h) { uint64_t t = g % h; g = h; h = t; }    
      uint64_t q_pll = g ? SI_DENOM / g : SI_DENOM;    
      double pll_spur = (pb == 0) ? 1e18    
                        : (double)(XT / 1000ULL) / (double)q_pll;    
    
      // Якорь: для кандидата [0] делитель d целый; для [1] — дробный    
      // через si_best_frac (общий путь с остальными тонами).    
      uint64_t aerr;    
      if (ci == 0) {    
        uint64_t fa = vco / d;    
        aerr = (fa > f0) ? fa - f0 : f0 - fa;    
      } else {    
        uint64_t a, p, q;    
        if (!si_best_frac(vco, f0, TOL, &a, &p, &q) ||  
            (p != 0 && a < 8) || a < 4) continue;  
        uint64_t den = a * q + p;    
        uint64_t lhs = (vco * q > f0 * den) ? vco * q - f0 * den    
                                            : f0 * den - vco * q;    
        aerr = lhs / den;   // мГц    
      }    
      if (aerr > TOL) continue;    
          
      // Скоринг спуров — только по ДРОБНЫМ MS (p!=0): у целого делителя  
      // дробного спура нет, учитывать его как q=1 обнулило бы метрики.  
      // min_q — худший (наименьший) знаменатель, min_off — худшая  
      // отстройка f/q. Кандидат "qualified", если min_off >= SI_SPUR_MIN_HZ  
      // (или дробных тонов нет вовсе). Если qualified-кандидатов нет —  
      // резерв: тот же порядок ключей среди остальных (сетка не отказывает).  
      uint64_t min_q = ~0ULL, min_off = ~0ULL;  
      bool ok = true;    
      for (uint8_t i = 0; i < n; i++) {    
        uint64_t a, p, q;    
        if (!si_best_frac(vco, freqs_mHz[i], TOL, &a, &p, &q) ||    
            (p != 0 && a < 8) || a < 4) {    
          ok = false; break;    
        }    
        if (p == 0) continue;                       // целый MS — вне скоринга  
        uint64_t off = (freqs_mHz[i] / 1000ULL) / q;  
        if (q < min_q)   min_q = q;  
        if (off < min_off) min_off = off;  
      }    
      if (!ok) continue;          
      bool pass = (min_q == ~0ULL) || (min_off >= SI_SPUR_MIN_HZ);  
            
      // Лексикографически: qualified → ошибка якоря → спур PLL →  
      // max min_q (слабее спур) → max min_off (дальше спур).  
      if ((pass && !best_pass) ||  
          (pass == best_pass &&  
           (aerr < best_aerr ||      
            (aerr == best_aerr &&      
             (pll_spur > best_pll_spur ||      
              (pll_spur == best_pll_spur &&  
               (min_q > best_min_q ||  
                (min_q == best_min_q && min_off > best_min_off)))))))) {      
        best_pass = pass; best_aerr = aerr; best_pll_spur = pll_spur;  
        best_min_q = min_q; best_min_off = min_off;  
        best_vco = vco; best_d = d;      
      }      
    }    
  }        
  if (!best_vco) {    
    Serial.printf("[PLL] FAIL: f0=%llu mHz (%llu Hz) — нет кандидатов VCO\n",    
                  (unsigned long long)f0,    
                  (unsigned long long)(f0 / 1000ULL));    
    return false;    
  }        
        
  // PLLA на best_vco (мГц → коэффициенты, округление к ближайшему)      
  uint64_t pa = best_vco / XT;  
  uint64_t pb = ((best_vco % XT) * SI_DENOM + XT / 2) / XT;  
  if (pb >= SI_DENOM) { ++pa; pb = 0; }  
  // Пишем во временный буфер: s_pll_regs обновляем только после  
  // подтверждённого захвата — иначе power_on() восстановил бы PLL,  
  // который никогда не был записан/захвачен.  
  uint8_t pll_tmp[8];  
  si_pack_div(pa, pb, SI_DENOM, pll_tmp);  
  Serial.printf("[PLL] write PLLA: a=%llu b=%llu c=%llu target_vco=%llu Hz regs:",  
                (unsigned long long)pa, (unsigned long long)pb,  
                (unsigned long long)SI_DENOM,  
                (unsigned long long)(best_vco / 1000ULL));  
  for (uint8_t i = 0; i < 8; i++) Serial.printf(" %02X", pll_tmp[i]);  
  Serial.println();  
  if (!si_write_burst(SI_REG_MSNA_P1, pll_tmp, 8)) return false;  
  if (!si_write(SI_REG_PLL_RESET, 0xA0)) return false;  
  delayMicroseconds(500);  
  if (!si_pll_wait_lock("tune")) return false;  // нет захвата — сетку не строим  
  memcpy(s_pll_regs, pll_tmp, 8);               // захват подтверждён — фиксируем  
  si_dump_regs("PLLA", SI_REG_MSNA_P1, 8);    
      
  // s_vco_mHz — ФАКТИЧЕСКИЙ VCO из записанных коэффициентов,      
  // а не целевой: иначе MS-расчёты идут от несуществующей частоты      
  s_vco_mHz = (pa * SI_DENOM + pb) * XT / SI_DENOM;          
  s_grid_n = 0;      // VCO сменился — кэш сетки от старого VCO невалиден    
  s_grid_pll = false; // и режим PLL-per-tone тоже: MS0 мог быть перезаписан    
  s_tune_min_off = best_min_off;   // для fallback-решения в prepare_grid    
  si_pll_check_lock("PLL");        
  Serial.printf("[PLL] anchor=%u D=%llu vco=%llu Hz anchor_err=%llu mHz "      
                "min_q=%llu min_off=%llu Hz pll_spur~%ld Hz%s%s%s\n",        
                anchor, (unsigned long long)best_d,        
                (unsigned long long)(s_vco_mHz / 1000ULL),        
                (unsigned long long)best_aerr,  
                best_min_q == ~0ULL ? 0ULL : best_min_q,  
                best_min_off == ~0ULL ? 0ULL : best_min_off,  
                best_pll_spur > 1e17 ? 0L : (long)best_pll_spur,        
                best_pll_spur > 1e17 ? " pll_int" : "",        
                best_pass ? "" : " NOQUAL",  
                s_vco_mHz < SI_PLL_MIN_HZ * 1000ULL ? " EXP" : "");        
  return true;  
}      

// ----------------------------------------------------------------------------  
// PLL-per-tone: для сеток, где дробный MS потребовал бы a<8 (f > ~110 МГц).  
// MS0 фиксируется ЦЕЛЫМ делителем d; сетка хранит коэффициенты PLLA  
// (VCO_i = f_i * d). Переключение тона = 8 байт PLLA + PLLA_RESET + захват  
// (<1 мс измерено — в слот 32 мс влезает). Цена: дробный PLL, spur ~23 Гц.  
// ----------------------------------------------------------------------------  
static bool si5351_prepare_grid_pll(const uint64_t* freqs_mHz, uint8_t n) {    
  // Делитель MS0: чётный целый, VCO всех тонов в диапазоне PLL.    
  // Два класса сеток:    
  //   УКВ (>110 МГц): минимальный d=6 — единственный вариант, VCO~870 МГц.    
  //   КВ (<=30 МГц): d ~ 600 МГц/f (десятки) — как в refs/UR5FFR: целый    
  //   MS без спуров делителя, дробный PLLA на тон.    
  //   f < ~660 кГц: d>900 не влезает в MS — R-divider ÷2^r (r=1..7),    
  //   тогда MS-делитель a = d/2^r, эффективный делитель a*2^r.    
  uint16_t d = 0;    
  uint8_t  rdiv = 0;    
  const uint64_t PLL_LO = SI_PLL_MIN_EXP_HZ * 1000ULL;    
  const uint64_t PLL_HI = SI_PLL_WORK_MAX_HZ * 1000ULL;    
    
  // Проверка: все тоны при делителе d дают VCO в диапазоне    
  #define PLLT_VCO_OK(dd) ({ bool _ok = true; \
    for (uint8_t _i = 0; _i < n; _i++) { \
      uint64_t _v = freqs_mHz[_i] * (dd); \
      if (_v < PLL_LO || _v > PLL_HI) { _ok = false; break; } } _ok; })    
    
  // Целевой d: VCO верхнего тона ~600 МГц, округление до чётного    
  uint64_t f_max = freqs_mHz[n - 1];    
  uint64_t d0 = (SI_PLL_MID_HZ * 1000ULL + f_max / 2) / f_max;    
  d0 = (d0 + 1) & ~1ULL;                       // до чётного вверх    
  if (d0 < 6) d0 = 6;    
  if (d0 <= 900 && PLLT_VCO_OK(d0)) {    
    d = (uint16_t)d0;    
  } else {    
    // Сканирование: первый чётный d, при котором все тоны в диапазоне    
    for (uint32_t cand = 6; cand <= 900; cand += 2) {    
      if (PLLT_VCO_OK(cand)) { d = (uint16_t)cand; break; }    
    }    
  }    
  // Не влезло в MS (a<=900) — R-divider: эффективный делитель a*2^r.    
  // Берём a чётным ~600 МГц/(f*2^r), r минимальный.    
  if (!d) {    
    for (uint8_t r = 1; r <= 7 && !d; r++) {    
      uint64_t d_eff0 = (SI_PLL_MID_HZ * 1000ULL + f_max / 2) / f_max;    
      uint64_t a0 = (d_eff0 >> r) & ~1ULL;     // чётный MS-делитель    
      if (a0 < 4) a0 = 4;    
      for (uint64_t a = a0; a <= 900; a += 2) {    
        if (PLLT_VCO_OK(a << r)) { d = (uint16_t)a; rdiv = r; break; }    
      }    
    }    
  }    
  if (!d) {    
    Serial.println("[PLL-T] FAIL: нет целого делителя — VCO вне диапазона");    
    return false;    
  }    
  uint32_t d_eff = (uint32_t)d << rdiv;        // полный делитель MS0    
  
  const uint64_t XT = si_xtal_mHz();    
  static uint8_t tmp[SI_GRID_MAX][8];    
  for (uint8_t i = 0; i < n; i++) {    
    uint64_t vt = freqs_mHz[i] * d_eff;                // целевой VCO, мГц    
    uint64_t pa = vt / XT;  
    uint64_t pb = ((vt % XT) * SI_DENOM + XT / 2) / XT;  
    if (pb >= SI_DENOM) { ++pa; pb = 0; }  
    if (pa < 15 || pa > 90) {                          // PLLA a в 15..90 по AN619  
      Serial.printf("[PLL-T] FAIL: tone%u PLLA a=%llu вне 15..90\n",  
                    i, (unsigned long long)pa);  
      return false;  
    }  
    si_pack_div(pa, pb, SI_DENOM, tmp[i]);  
    s_grid_mHz[i] = freqs_mHz[i];  
    // Фактическая частота тона: XT*(pa+pb/c)/d — для контроля ошибки  
    uint64_t vco = (pa * SI_DENOM + pb) * XT / SI_DENOM;    
    s_grid_vco_mHz[i] = vco;            // фактический VCO тона — для тени    
    uint64_t fa = vco / d_eff;      
    long err = (long)(fa > freqs_mHz[i] ? fa - freqs_mHz[i]    
                                        : freqs_mHz[i] - fa);    
    Serial.printf("[PLL-T] tone%u f=%llu Hz d=%lu%s PLLA a=%llu b=%llu err=%ld mHz\n",    
                  i, (unsigned long long)(freqs_mHz[i] / 1000ULL),    
                  (unsigned long)d_eff, rdiv ? " (R)" : "",    
                  (unsigned long long)pa, (unsigned long long)pb, err);    
  }    
    
  // MS0 = целый d (+ R-divider в битах [6:4] регистра 44) — на всю посылку    
  uint8_t ms[8];    
  si_pack_div(d, 0, 1, ms);    
  ms[2] &= ~0x0C;                       // снять DIVBY4    
  ms[2] |= (rdiv & 0x07) << 4;          // R-divider ÷2^r (0 при rdiv=0)    
  if (!si_write_burst(SI_REG_MS0_P1, ms, 8)) return false;  
  // CLK0_CTRL: fractional (0x0F) — без MSx_INT, чтобы не метать режим  
  if (s_clk_ctrl[0] != 0x0F || s_divby4[0]) {  
    if (!si_write(SI_REG_CLK0_CTRL, 0x80)) return false;  
    delayMicroseconds(50);  
    if (!si_write(SI_REG_CLK0_CTRL, 0x0F)) return false;  
    s_clk_ctrl[0] = 0x0F;  
    s_divby4[0] = false;  
  }  
  
  // Первичная установка PLLA на VCO первого тона — С reset: скачок от  
  // прежнего VCO может быть большим (875→592 МГц), без reset петля  
  // не дотянет. Дальнейшие тоны — без reset (скачки ~200 кГц).  
  if (!si_write_burst(SI_REG_MSNA_P1, tmp[0], 8)) return false;  
  if (!si_write(SI_REG_PLL_RESET, 0xA0)) return false;  
  delayMicroseconds(500);  
  if (!si_pll_wait_lock("pll-t")) return false;  
  memcpy(s_pll_regs, tmp[0], 8);  
  s_vco_mHz = s_grid_vco_mHz[0];  
  
  memcpy(s_grid_regs, tmp, sizeof(tmp));      
  s_grid_n = n;      
  s_grid_pll = true;      
  s_grid_div = d;      
  s_grid_rdiv = rdiv;    
  Serial.printf("[PLL-T] grid: n=%u d=%lu rdiv=%u — переключение через PLLA\n",    
                n, (unsigned long)d_eff, rdiv);    
  return true;    
}    

bool si5351_prepare_grid(const uint64_t* freqs_mHz, uint8_t n) {          
  if (n > SI_GRID_MAX || n == 0 || !s_present) return false;          
  if (rt.state == ST_TX_ACTIVE) {    
    Serial.println("[GRID] FAIL: TX active — сначала TXSTOP");    
    return false;    
  }    
  // Sanity: freqs_mHz должны быть в мГц. <4 кГц — вероятно, пришли Гц.    
  for (uint8_t i = 0; i < n; i++)    
    if (freqs_mHz[i] < 4000000ULL) {    
      Serial.printf("[GRID] FAIL: tone%u=%llu — похоже на Гц, нужны мГц\n",    
                    i, (unsigned long long)freqs_mHz[i]);    
      return false;    
    }    
  // Грубая верхняя граница по целому делителю a>=6. Реальная  
  // синтезируемость (дробный MS требует a>=8) выясняется в tune_pll.  
  for (uint8_t i = 0; i < n; i++)          
    if (freqs_mHz[i] / 1000ULL > SI_PLL_MAX_HZ / 6) {    
      Serial.printf("[GRID] FAIL: tone%u f=%llu Hz > %llu Hz (a>=6)\n",    
                    i, (unsigned long long)(freqs_mHz[i] / 1000ULL),    
                    (unsigned long long)(SI_PLL_MAX_HZ / 6));    
      return false;    
    }    
  si_bus_claim();      
  s_grid_n = 0;   // кэш невалиден сразу: при отказе ниже set_freq не      
                  // возьмёт тоны, рассчитанные под прежний VCO      
  s_grid_pll = false;    
  s_grid_rdiv = 0;    
  // КВ (<=30 МГц): integer-MS (тоны через PLLA) используем только для узких/медленных
  // сеток (n <= 32). Для SSTV (n = 177 тонов, пиксели 0.27..0.45 мс) нужен статичный
  // PLL и мгновенная перестройка делителя MS0 за 1 I2C-пакет без задержки PLL lock.
  bool fast_fsk2 = (n == 2 && (freqs_mHz[1] - freqs_mHz[0]) >= 1000000ULL);
  if (n <= 32 && !fast_fsk2 && freqs_mHz[n - 1] <= 30000000000ULL) {
    if (si5351_prepare_grid_pll(freqs_mHz, n)) return true;    
    Serial.println("[PLL-T] integer-MS failed, fallback to tune_pll");    
    s_grid_pll = false;    
  }    

  // Проход 1: допуск 0.5 Гц. Проход 2: 5 Гц — на УКВ ошибка округления            
  // PLLA (~±0.6 Гц на тон) не давала ни одному кандидату пройти.          
  if (!si5351_tune_pll(freqs_mHz, n, 500)) {          
    Serial.println("[PLL] pass1 tol=500 failed, retry tol=5000");        
    if (!si5351_tune_pll(freqs_mHz, n, 5000)) {    
      // Обычная сетка невозможна (дробный MS при a<8 — шум, измерено).    
      // PLL-per-tone: MS0 = целый d, на каждый тон перестраиваем PLLA    
      // (VCO = f_tone * d, дробный PLL — spur ~23 Гц, но не шум).    
      return si5351_prepare_grid_pll(freqs_mHz, n);    
    }    
  }        
  // Сетка собрана, но лучший кандидат NOQUAL с БЛИЗКИМИ спурами    
  // (min_off < 2 кГц — в полосе приёмника, как 443 Гц на 50 МГц):    
  // integer-MS режим чище — целый делитель без спуров, цена лишь    
  // pll_spur десятков Гц. ~0 = дробных MS нет — fallback не нужен.    
  // Если prepare_grid_pll не вышел — остаёмся на NOQUAL-сетке:    
  // близкий слабый спур лучше, чем отказ передачи.    
  if (s_tune_min_off != ~0ULL && s_tune_min_off < 2000ULL) {    
    Serial.printf("[GRID] min_off=%llu Hz < 2 kHz — пробуем integer-MS\n",    
                  (unsigned long long)s_tune_min_off);    
    if (si5351_prepare_grid_pll(freqs_mHz, n)) return true;    
    Serial.println("[GRID] integer-MS failed — остаёмся на NOQUAL-сетке");    
    // tune_pll уже записал PLLA и s_vco_mHz — MS-сетка ниже соберётся    
    // от фактического VCO, рассинхрона нет.    
  }    
  // Во временный массив: при ошибке на i-м тоне кэш не остаётся  
  // частично заполненным под новый VCO  
  static uint8_t tmp_regs[SI_GRID_MAX][8];
  for (uint8_t i = 0; i < n; i++) {    
    if (!si_calc_ms(s_vco_mHz, freqs_mHz[i], s_grid_tol_mHz,    
                    tmp_regs[i], nullptr)) {    
      s_grid_n = 0;                       // кэш невалиден  
      return false;  
    }  
    s_grid_mHz[i] = freqs_mHz[i];  
  }  
  memcpy(s_grid_regs, tmp_regs, sizeof(tmp_regs));  
  s_grid_n = n;  
  // Дамп упакованных коэффициентов каждого тона — что реально уйдёт в MS0  
  for (uint8_t i = 0; i < n; i++) {  
    Serial.printf("[GRID] tone%u f=%llu Hz regs:", i,  
                  (unsigned long long)(s_grid_mHz[i] / 1000ULL));  
    for (uint8_t j = 0; j < 8; j++) Serial.printf(" %02X", s_grid_regs[i][j]);  
    Serial.println();  
  }  
  return true;  
}  
  
// ----------------------------------------------------------------------------  
// Установка частоты: кэш сетки → быстрый пакет; иначе расчёт на месте  
// ----------------------------------------------------------------------------  
static uint8_t s_last_ms0_regs[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

void si5351_set_fast_i2c(bool fast) {
  if (s_wire && s_present) {
    s_wire->setClock(fast ? 1000000UL : 400000UL);
    memset(s_last_ms0_regs, 0xFF, sizeof(s_last_ms0_regs));
  }
}

bool si5351_set_freq_mHz(uint64_t freq_mHz) {      
  if (!s_present) return false;      
      
  const uint8_t* regs = nullptr;          
  uint8_t tmp[8];      
  uint8_t idx = 0;  
  if (s_grid_n >= 2 && freq_mHz >= s_grid_mHz[0] && freq_mHz <= s_grid_mHz[s_grid_n - 1]) {
    uint64_t step = s_grid_mHz[1] - s_grid_mHz[0];
    if (step > 0) {
      uint64_t guess = (freq_mHz - s_grid_mHz[0] + step / 2) / step;
      if (guess < s_grid_n && s_grid_mHz[guess] == freq_mHz) {
        regs = s_grid_regs[guess];
        idx = (uint8_t)guess;
      }
    }
  }
  if (!regs) {
    for (uint8_t i = 0; i < s_grid_n; i++) {      
      if (s_grid_mHz[i] == freq_mHz) { regs = s_grid_regs[i]; idx = i; break; }      
    }
  }
  // PLL-per-tone: regs = коэффициенты PLLA, а не MS0. Переключение =  
  // запись PLLA без reset и без глушения выхода: b меняется на ~0.002%,  
  // PLL плавно дотягивает VCO — узкий чирп ~200 мкс вместо широкого  
  // транзиента после reset+relock. Mute/unmute через OEB убран: сам  
  // давал амплитудные щелчки на каждом символе (всплески на водопаде).  
  // MS0 не трогаем — он целый d.  
  if (regs && s_grid_pll) {  
    if (!si_write_burst(SI_REG_MSNA_P1, regs, 8)) return false;  
    if (!si_pll_wait_lock_quiet()) return false;   // контроль захвата  
    // Тень PLLA и s_vco_mHz — от фактически записанных коэффициентов  
    memcpy(s_pll_regs, regs, 8);  
    s_vco_mHz = s_grid_vco_mHz[idx];  
    return true;  
  }  
  if (!regs) {      
    // В TX промах кэша = сетка стёрта из-под автомата (CARRIER/power_on  
    // во время посылки). Пересчёт на месте под текущий VCO дал бы тон  
    // не той сетки — честный отказ с диагностикой вместо мусора в эфире.  
    if (rt.state == ST_TX_ACTIVE) {    
      Serial.printf("[MS] FAIL: tone %llu Hz вне сетки (кэш стёрт в TX)\n",    
                    (unsigned long long)(freq_mHz / 1000ULL));    
      return false;    
    }    
    if (!si5351_calc_multisynth(freq_mHz, tmp)) return false;      
    tmp[2] &= ~0x0C;                   // снять DIVBY4 после CARRIER >146 МГц      
    regs = tmp;      
  }      
  // После DIVBY4-CARRIER на CLK0: снять режим и вернуть fractional.    
  // PDN-цикл сбрасывает залипшее состояние multisynth.    
  if (s_divby4[0]) {      
    // Выход в PDN на весь переход: сначала обычный MS0 (сброс DIVBY4    
    // в битах [3:2] регистра +2), потом fractional mode — иначе    
    // промежуточное состояние с несовместимыми настройками.    
    if (!si_write(SI_REG_CLK0_CTRL, 0x80)) return false;   // CLKx_PDN=1  
    delayMicroseconds(50);  
    if (!si_write_burst(SI_REG_MS0_P1, regs, 8)) return false;  
    // Сетка всегда fractional (0x0F): MSx_INT не переключаем на тонах —  
    // метание integer/fractional на каждый символ хуже, чем джиттер  
    // целого делителя в fractional-режиме.  
    if (!si_write(SI_REG_CLK0_CTRL, 0x0F)) return false;  
    s_divby4[0] = false;  
    s_clk_ctrl[0] = 0x0F;  
    return true;  
  }      
  // CARRIER мог оставить MSx_INT=1 (чётный целый делитель) — для  
  // дробного тона это несовместимо: сброс через PDN-цикл.  
  if (s_clk_ctrl[0] != 0x0F) {  
    if (!si_write(SI_REG_CLK0_CTRL, 0x80)) return false;  
    delayMicroseconds(50);  
    if (!si_write_burst(SI_REG_MS0_P1, regs, 8)) return false;  
    if (!si_write(SI_REG_CLK0_CTRL, 0x0F)) return false;  
    s_clk_ctrl[0] = 0x0F;  
    s_divby4[0] = false;  
    return true;  
  }  
  // Если P3 (regs[0..1]) не изменился — пишем только 6 байт P1/P2 (reg 44..49)
  if (regs[0] == s_last_ms0_regs[0] && regs[1] == s_last_ms0_regs[1]) {
    memcpy(s_last_ms0_regs, regs, 8);
    return si_write_burst(SI_REG_MS0_P1 + 2, regs + 2, 6);
  }
  memcpy(s_last_ms0_regs, regs, 8);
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
  if (!si_write(SI_REG_OUTPUT_EN, s_oeb_shadow)) {  
    Serial.println("[SI] power_on: OEB write FAIL");  
    return;  
  }  
  if (!si_write(SI_REG_CLK0_CTRL, 0x0F)) {   // fractional MS — как в init/carrier  
    Serial.println("[SI] power_on: CLK0_CTRL write FAIL");  
    return;  
  }  
  if (!si_write_burst(SI_REG_MSNA_P1, s_pll_regs, 8)) {  // фактические регистры PLLA  
    Serial.println("[SI] power_on: PLLA write FAIL");  
    return;  
  }  
  if (!si_write(SI_REG_PLL_RESET, 0xA0)) {  
    Serial.println("[SI] power_on: PLL_RESET write FAIL");  
    return;  
  }  
  delayMicroseconds(500);  
  si_pll_wait_lock("pwr");   // диагностика: захват после power-cycle  
  s_divby4[0] = s_divby4[1] = s_divby4[2] = false;  
  s_clk_ctrl[0] = s_clk_ctrl[1] = s_clk_ctrl[2] = 0x0F;    
  s_grid_n = 0;      // MS0 в чипе стёрт — кэш сетки недействителен  
  s_grid_pll = false; // и режим: PLLA-коэффициенты кэша тоже стёрты  
}    

// ----------------------------------------------------------------------------    
// Тестовая несущая на CLK0..CLK2 (команда CARRIER)    
// Регистры Si5351A: OEB=3, CLKx_CTRL=16+clk, MSx база=42+8*clk    
// ----------------------------------------------------------------------------    
bool si5351_carrier(uint8_t clk, uint64_t freq_mHz, bool on) {          
  if (clk > 2 || !s_present || !s_wire) return false;          
  // CARRIER перестраивает PLLA и стирает кэш сетки (s_grid_n=0,  
  // s_grid_pll=false). При активном JTTY автомат продолжает слать  
  // set_freq со старыми тонами → каждый вызов FAIL → цикл TX_ABORT  
  // вплоть до watchdog. Отказ — дешевле, чем рассинхрон.  
  if (rt.state == ST_TX_ACTIVE) {    
    Serial.println("[CARR] FAIL: TX active — сначала TXSTOP");    
    return false;    
  }    
  si_bus_claim();        
        
  // OEB не читаем из чипа — requestFrom на разделённой шине виснет; по тени      
  if (!on) {             
    s_oeb_shadow |= (1 << clk);              // бит = 1 → выход off        
    return si_write(SI_REG_OUTPUT_EN, s_oeb_shadow);        
  }    
      
  // Частота: перебор кандидатов VCO — выбираем делитель с максимальной  
  // отстройкой спура (min q → max f/q), точность 0 мГц для несущей.  
  // Дробный делитель a < 6 нестабилен (145 МГц при VCO=600 давал ~76).  
  // Режимы:  
  //   f <= 146.6 МГц — обычный MS, a>=6, VCO = f*D (D=6..8 чётные);  
  //   f >  146.6 МГц — DIVBY4 (делитель ровно 4), VCO = f*4 → до 225 МГц.  
  uint64_t f_hz = freq_mHz / 1000ULL;    
  if (f_hz == 0) {    
    Serial.println("[CARR] invalid frequency");    
    return false;    
  }    
  const uint64_t XT = si_xtal_mHz();    
  bool divby4 = false;  
  uint64_t best_vco = 0, best_a = 0, best_p = 0, best_q = 0;  
  double   best_spur = -1;  
  
  Serial.printf("[CARR] clk=%u f=%llu Hz vco=%llu Hz\n",  
                clk, (unsigned long long)f_hz,  
                (unsigned long long)(s_vco_mHz / 1000ULL));  
  
  if (f_hz > SI_PLL_MAX_HZ / 6) {  
    // DIVBY4: единственный вариант — VCO = f*4.  
    // Мёртвая зона: f > 146.6 МГц требует VCO > 586 МГц при ÷4,  
    // но f < 150 МГц даёт VCO < 600 МГц — ниже штатного минимума PLL.  
    uint64_t v = f_hz * 4;    
    if (v < SI_PLL_MIN_HZ || v > SI_PLL_WORK_MAX_HZ) {    
      Serial.printf("[CARR] FAIL: f=%llu Hz — VCO=%llu Hz вне %llu..%llu "    
                    "(мёртвая зона 146.7..150 МГц)\n",    
                    (unsigned long long)f_hz, (unsigned long long)v,    
                    (unsigned long long)SI_PLL_MIN_HZ,    
                    (unsigned long long)SI_PLL_WORK_MAX_HZ);    
      return false;    
    }    
    best_vco = v * 1000ULL; divby4 = true;  
  } else {  
    // Кандидаты: текущий VCO + f*D для чётных D=6..12 в диапазоне  
    // (включая экспериментальный низ 400 МГц — больше целых делителей).  
    // Скоринг лексикографический:  
    //   1) exact MS (p=0) — нет спуров делителя;  
    //   2) целый PLL (pb=0) — нет спуров PLLA. Рваный тон при exact MS  
    //      был именно от дробного PLLA (pb/0xFFFFF → модуляция в Гц);  
    //   3) max отстройка спура PLL ~XT/q_pll, затем max f/q.  
    uint64_t cand[12]; uint8_t nc = 0;  
    cand[nc++] = s_vco_mHz;  
    for (uint64_t d = 6; d <= 12; d += 2) {    
      uint64_t v = freq_mHz * d;    
      if (v >= SI_PLL_MIN_EXP_HZ * 1000ULL && v <= SI_PLL_WORK_MAX_HZ * 1000ULL)    
        cand[nc++] = v;    
      // Ближайший кратный кварцу VCO — целый PLL (pb=0), спуров PLLA нет.    
      // MS при этом дробный, но его спур f/q дальше и слабее PLL-ных.    
      uint64_t vr = ((v + XT / 2) / XT) * XT;    
      if (vr != v && vr >= SI_PLL_MIN_EXP_HZ * 1000ULL &&    
          vr <= SI_PLL_WORK_MAX_HZ * 1000ULL)    
        cand[nc++] = vr;    
    }    
    bool best_exact = false, best_pll_int = false;  
    double best_pll_spur = -1;  
    for (uint8_t i = 0; i < nc; i++) {    
      uint64_t a, p, q;    
      if (!si_best_frac(cand[i], freq_mHz, 0, &a, &p, &q)) continue;  
      // Целый делитель: a>=4 (CARRIER 145.8 МГц с a=6 int — чист).  
      // Дробный: a>=8 — a=6 frac даёт широкополосный шум (измерено).  
      if (p == 0 ? a < 4 : a < 8) continue;  
      bool ex = (p == 0);  
      double spur = (double)f_hz / (double)q;  
      // Дробность PLLA для этого VCO: pb = (vco%XT)*0xFFFFF/XT.  
      // Спур PLL ~ XT/q_pll, где q_pll — сокращённый знаменатель pb/0xFFFFF.  
      uint64_t pb = ((cand[i] % XT) * SI_DENOM + XT / 2) / XT;  
      if (pb >= SI_DENOM) pb = 0;                 // перенос → целый PLL  
      bool pll_int = (pb == 0);  
      uint64_t g = pb, h = SI_DENOM;  
      while (h) { uint64_t t = g % h; g = h; h = t; }   // НОД  
      uint64_t q_pll = g ? SI_DENOM / g : SI_DENOM;  
      double pll_spur = pll_int ? 1e18 : (double)(XT / 1000ULL) / (double)q_pll;  
      if ((ex && !best_exact) ||  
          (ex == best_exact &&  
           ((pll_int && !best_pll_int) ||  
            (pll_int == best_pll_int &&  
             (pll_spur > best_pll_spur ||  
              (pll_spur == best_pll_spur && spur > best_spur)))))) {  
        best_exact = ex; best_pll_int = pll_int;  
        best_pll_spur = pll_spur; best_spur = spur;  
        best_vco = cand[i]; best_a = a; best_p = p; best_q = q;  
      }  
    }  
    if (!best_vco) return false;  
    Serial.printf("[CARR] candidates: best vco=%llu Hz a=%llu p/q=%llu/%llu "  
                  "spur~%ld Hz pll_spur~%ld Hz%s%s%s\n",  
                  (unsigned long long)(best_vco / 1000ULL),  
                  (unsigned long long)best_a,  
                  (unsigned long long)best_p, (unsigned long long)best_q,  
                  (long)best_spur,  
                  best_pll_int ? 0L : (long)best_pll_spur,  
                  best_exact ? " exact" : "",  
                  best_pll_int ? " pll_int" : "",  
                  best_vco < SI_PLL_MIN_HZ * 1000ULL ? " EXP" : "");  
  }  
  
  // Retune PLLA, если выбранный VCO отличается от текущего  
  if (best_vco != s_vco_mHz) {  
    uint64_t pa = best_vco / XT;  
    uint64_t pb = ((best_vco % XT) * SI_DENOM + XT / 2) / XT;  
    if (pb >= SI_DENOM) { ++pa; pb = 0; }  
    // Во временный буфер: s_pll_regs обновляем только после подтверждённого  
    // захвата — иначе power_on() восстановил бы PLL, не бывший в чипе.  
    uint8_t pll_tmp[8];  
    si_pack_div(pa, pb, SI_DENOM, pll_tmp);    
    Serial.printf("[CARR] write PLLA: a=%llu b=%llu c=%llu regs:",    
                  (unsigned long long)pa, (unsigned long long)pb,    
                  (unsigned long long)SI_DENOM);    
    for (uint8_t i = 0; i < 8; i++) Serial.printf(" %02X", pll_tmp[i]);    
    Serial.println();    
    if (!si_write_burst(SI_REG_MSNA_P1, pll_tmp, 8)) return false;      
    if (!si_write(SI_REG_PLL_RESET, 0xA0)) return false;      
    delayMicroseconds(500);            // захват PLL после reset      
    if (!si_pll_wait_lock("carr")) return false;  // нет захвата — выход не включаем      
    memcpy(s_pll_regs, pll_tmp, 8);    // захват подтверждён — фиксируем тень  
    si_dump_regs("PLLA", SI_REG_MSNA_P1, 8);    
    // Фактический VCO из записанных коэффициентов    
    s_vco_mHz = (pa * SI_DENOM + pb) * XT / SI_DENOM;      
    s_grid_n = 0;      // VCO сменился — кэш сетки от старого VCO невалиден  
    s_grid_pll = false; // и режим PLL-per-tone: MS0 перезаписан ниже  
    Serial.printf("[CARR] VCO retuned: %llu Hz (%s)\n",      
                  (unsigned long long)(s_vco_mHz / 1000ULL),    
                  divby4 ? "D=4 DIVBY4" : "MS");    
  }    
    
  uint8_t regs8[8];  
  uint64_t a2 = 0, p2 = 0, q2 = 1;   // фактический делитель MS — для MSx_INT  
  if (divby4) {      
    // DIVBY4: P1=0 (a=4), P2=0, P3=1 + биты [3:2]=11 в MSx+2      
    memset(regs8, 0, 8);      
    regs8[1] = 0x01;                    // P3 = 1 (младший байт)      
    regs8[2] = 0x0C;                    // MSx_DIVBY4      
  } else {      
    // MS считаем от ФАКТИЧЕСКОГО VCO (s_vco_mHz), а не от целевого      
    // кандидата: pb округлялся, фактический VCO отличается на ~единицы      
    // Гц — делитель из cand[i] давал бы систематический сдвиг частоты.      
    if (!si_best_frac(s_vco_mHz, freq_mHz, 0, &a2, &p2, &q2) ||    
        (p2 == 0 ? a2 < 4 : a2 < 8)) {        
      // Фактический VCO не делится точно — ближайшая дробь в 1 Гц        
      if (!si_best_frac(s_vco_mHz, freq_mHz, 1000, &a2, &p2, &q2) ||    
          (p2 == 0 ? a2 < 4 : a2 < 8))        
        return false;        
    }        
    si_pack_div(a2, p2, q2, regs8);      
    regs8[2] &= ~0x0C;                  // снять DIVBY4, если был ранее      
  }      
      
  // Пишем MSx (база 42 + 8*clk)        
  if (!si_write_burst(SI_REG_MS0_P1 + 8 * clk, regs8, 8)) return false;        
        
  // CLKx_CTRL (16+clk): powered up, src PLLA, drive 8 mA.  
  // Бит 6 = MSx_INT: по AN619 для ЧЁТНОГО ЦЕЛОГО делителя (p=0, a чётное)  
  // положен integer-режим — меньше джиттер. Для дробного и нечётного  
  // целого — fractional (INT=0). DIVBY4 — всегда 0x4F.  
  // При СМЕНЕ режима multisynth залипает внутренне — лечится  
  // power-cycle драйвера через CLKx_PDN.  
  bool ms_int = divby4 || (p2 == 0 && (a2 & 1) == 0);  
  uint8_t new_ctrl = ms_int ? 0x4F : 0x0F;  
  if (s_divby4[clk] != divby4 || s_clk_ctrl[clk] != new_ctrl) {  
    if (!si_write(SI_REG_CLK0_CTRL + clk, 0x80)) return false;  // CLKx_PDN=1  
    delayMicroseconds(50);  
    // Тень меняем только после подтверждённой записи нового режима —  
    // иначе при неудачной записи тень расходится с чипом.  
    if (!si_write(SI_REG_CLK0_CTRL + clk, new_ctrl)) return false;  
    s_divby4[clk] = divby4;  
    s_clk_ctrl[clk] = new_ctrl;  
  } else if (!si_write(SI_REG_CLK0_CTRL + clk, new_ctrl)) {  
    return false;  
  }  
      
  // OEB: бит = 0 → выход on. Тень обновляем только при успешной записи —  
  // иначе тень «выход on» при реально выключенном выходе.  
  uint8_t oeb = s_oeb_shadow & ~(1 << clk);  
  bool ok = si_write(SI_REG_OUTPUT_EN, oeb);  
  if (ok) s_oeb_shadow = oeb;  
  si_dump_regs("MSx", SI_REG_MS0_P1 + 8 * clk, 8);  
  si_print_status("carr");  
  return ok;  
}  

// Фактический VCO после автотюна — для калибровки XOSC_PPB и диагностики    
uint64_t si5351_vco_hz() { return s_vco_mHz / 1000ULL; }      

TwoWire* si5351_wire() { return s_wire; }  