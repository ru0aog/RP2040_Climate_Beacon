// ============================================================================  
// src/vfo/vfo_si5351.cpp — бэкенд Si5351 под контракт VfoEngine (спецификация V2.3)  
// Особенности:  
//  - смена тона = I2C-транзакция ~250 мкс; дедлайн мягкий — опоздавший    
//    тон переключается немедленно (пропуск символа хуже опоздания);    
//  - на время посылки Wire1 захвачена (beacon_i2c_busy): чужой I2C молчит;    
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
static uint64_t s_grid_mHz[180];  // до 180 тонов (JTTY/MFSK — до 33, SSTV — 177)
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

// Перепривязка шины к пинам Si5351 — паттерн I2C_*_restart() из RP2040_beacon.    
// Wire1 делится с DS3231/AT24Cxx на других пинах: перед транзакцией    
// возвращаем контроллер на свою пару.    
// ВНИМАНИЕ: только вне горячего пути (init/start/stop/is_ready).    
// В si_set_tone не вызывать — end()+begin() ~мс, ломает тайминг JTTY.    
static TwoWire* s_wire = nullptr;  
  
static void si_bus_restart(void) {  
  if (!s_wire) return;  
  s_wire->end();  
  s_wire->setSDA(device_SI[2]);  
  s_wire->setSCL(device_SI[3]);  
  s_wire->begin();  
  s_wire->setClock(400000);  
}  

// ----------------------------------------------------------------------------  
// VfoEngine  
// ----------------------------------------------------------------------------  
static bool si_init(void) {    
  if (device_SI[0] != 1) return false;          // нет в таблице устройств    
    
  s_wire = (device_SI[1] == 0) ? &Wire : &Wire1;      
  // Шину поднимаем сами по дескриптору: после BI_BASIC (без скана)      
  // пины Wire1 не настроены, и транзакции ушли бы на дефолтные.      
  si_bus_restart();      
  if (!si5351_init(s_wire)) return false;      
    
  s_initialized = true;    
  return true;    
}    
  
static bool si_prepare_grid(uint64_t base_mHz, uint64_t step_mHz, uint8_t ntones,  
                            bool /*allow_snap*/) {
  if (!s_initialized || ntones > 180) return false;  
  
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
  si_bus_restart();      
  if (!si5351_set_freq_mHz(s_grid_mHz[0])) return false;        
  si5351_output_enable(true);    
  // Wire1 захвачена: флаг beacon_i2c_busy поднимет автомат при входе в TX_ACTIVE  
  return true;    
}    
  
static void si_stop(void) {      
  si_bus_restart();   // output_enable — тоже I2C-транзакция;      
                      // RTC-пинг мог перепривязать Wire1 на GP14/15      
  si5351_output_enable(false);    
  // флаг beacon_i2c_busy снимет автомат при выходе из TX_ACTIVE  
}    
  
static bool si_set_tone(uint8_t idx) {    
  if (!s_grid_ok || idx >= s_ntones) return false;    
    
  // Дедлайн мягкий: если граница символа уже наступила — переключаем  
  // немедленно (опоздание < схлопывания/обрыва). Отказ только если  
  // транзакция гарантированно не успеет ДО границы — но и тогда лучше  
  // поздний тон, чем TX_ABORT: возвращаем true и переключаем.  
  // Жёсткий отказ оставлен для случая "дедлайн в будущем, но запаса нет"  
  // — там переключение всё равно выполняем: пропуск символа хуже.  
  (void)SI_TONE_MARGIN_US; (void)s_tone_deadline_us;  
    
  // si_bus_restart() убран из горячего пути: end()+begin() на каждый    
  // символ — ~мс непредсказуемой задержки, главный источник рванины.    
  // Шина привязана в si_start() и защищена флагом beacon_i2c_busy:    
  // rtc_poll/датчики/fm_update пропускают обращения к Wire1, пока    
  // идёт посылка — перепривязки на чужие пины не случится.    
  return si5351_set_freq_mHz(s_grid_mHz[idx]);         
}    
  
static void si_poll(void) { /* нет фоновой работы */ }  
  
static bool si_is_ready(void) {      
  if (!s_initialized) return false;    
  si_bus_restart();    
  return si5351_ping();      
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
