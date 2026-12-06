// ============================================================================  
// vfo_si5351.cpp — бэкенд Si5351 под контракт VfoEngine (спецификация V2.3)  
// Особенности:  
//  - смена тона = I2C-транзакция → внутренний дедлайн: если до границы  
//    символа осталось меньше SI_TONE_MARGIN_US — отказ (false → TX_ABORT);  
//  - фазовая непрерывность не гарантируется (для JTTY не критично);  
//  - разгон clk_sys и Core 1 не используются.  
// ============================================================================  
  
#include "vfo_iface.h"  
#include "si5351_driver.h"  
#include "../diagnostics.h"  
#include "../beacon_state.h"  
#include "../storage/config_parser.h"  
  
extern HwConfig hw_cfg;  
extern uint8_t  device_SI[5];   // board_init: [0]=found [1]=wire [2]=sda [3]=scl [4]=addr  
  
// Запас до границы символа: транзакция ~8 байт на 400 кГц ≈ 250 мкс,  
// берём с запасом. Уточнить измерением на железе (испытание Si5351).  
#define SI_TONE_MARGIN_US  2000  
  
// ----------------------------------------------------------------------------  
static bool     s_initialized = false;  
static bool     s_grid_ok     = false;  
static uint64_t s_grid_mHz[8];  
static uint8_t  s_ntones      = 0;  
static uint64_t s_base_mHz    = 0;  
  
// Дедлайн текущего символа — выставляет mode через vfo_si5351_set_deadline()  
static volatile uint64_t s_tone_deadline_us = 0;  
  
// ----------------------------------------------------------------------------  
// API для mode: граница символа (t_{n+1}), до которой set_tone обязан успеть  
// ----------------------------------------------------------------------------  
void vfo_si5351_set_deadline(uint64_t t_boundary_us) {  
  s_tone_deadline_us = t_boundary_us;  
}  
  
// ----------------------------------------------------------------------------  
// VfoEngine  
// ----------------------------------------------------------------------------  
static bool si_init(void) {    
  if (device_SI[0] != 1) return false;          // нет в таблице устройств    
    
  TwoWire* w = (device_SI[1] == 0) ? &Wire : &Wire1;    
  // Шину поднимаем сами по дескриптору: после BI_BASIC (без скана)    
  // пины Wire1 не настроены, и транзакции ушли бы на дефолтные.    
  w->setSDA(device_SI[2]);    
  w->setSCL(device_SI[3]);    
  w->begin();    
  w->setClock(400000);   // смена тона = транзакция; 400 кГц ≈ 250 мкс на 8 байт    
  if (!si5351_init(w)) return false;    
    
  s_initialized = true;    
  return true;    
}    
  
static bool si_prepare_grid(uint64_t base_mHz, uint64_t step_mHz, uint8_t ntones) {  
  if (!s_initialized || ntones > 8) return false;  
  
  for (uint8_t i = 0; i < ntones; i++)  
    s_grid_mHz[i] = base_mHz + (uint64_t)i * step_mHz;  
  
  // Валидация + предвычисление multisynth в кэш драйвера    
  if (!si5351_prepare_grid(s_grid_mHz, ntones)) {    
    s_grid_ok = false;    
    return false;    
  }    
  s_ntones   = ntones;  
  s_base_mHz = base_mHz;  
  s_grid_ok  = true;  
  return true;  
}  
  
static bool si_start(void) {  
  if (!s_grid_ok) return false;  
  if (!si5351_set_freq_mHz(s_grid_mHz[0])) return false;    
  si5351_output_enable(true);  
  return true;  
}  
  
static void si_stop(void) {  
  si5351_output_enable(false);  
}  
  
static bool si_set_tone(uint8_t idx) {  
  if (!s_grid_ok || idx >= s_ntones) return false;  
  
  // Дедлайн: если до границы символа осталось меньше запаса — отказ.  
  // Лучше пропустить символ (TX_ABORT), чем накопить временную ошибку.  
  if (s_tone_deadline_us != 0 &&  
      time_us_64() + SI_TONE_MARGIN_US > s_tone_deadline_us) {  
    return false;  
  }  
  return si5351_set_freq_mHz(s_grid_mHz[idx]);    
}  
  
static void si_poll(void) { /* нет фоновой работы */ }  
  
static bool si_is_ready(void) {    
  // si5351_ping() должен использовать ту же шину, что и si_init —    
  // проверьте, что драйвер хранит TwoWire* из si5351_init(),    
  // а не ходит по дефолтному Wire.    
  return s_initialized && si5351_ping();    
}    
  
static uint64_t si_actual_mHz(void) {  
  return s_base_mHz;   // Si5351 не сообщает фактическую частоту  
}  
  
// ----------------------------------------------------------------------------  
static const VfoEngine s_si_engine = {  
  .init         = si_init,  
  .prepare_grid = si_prepare_grid,  
  .start        = si_start,  
  .stop         = si_stop,  
  .set_tone     = si_set_tone,  
  .poll         = si_poll,  
  .is_ready     = si_is_ready,  
  .actual_mHz   = si_actual_mHz,  
};  
  
const VfoEngine* vfo_engine_si5351(void) { return &s_si_engine; }  
