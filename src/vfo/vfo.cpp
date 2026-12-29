// ============================================================================
// src/vfo/vfo.cpp — выбор бэкенда, делегирование вызовов и runtime-откат
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "vfo.h"
#include "vfo_dds.h"
#include "vfo_pdds.h"           // PIO-DDS движок (не-GPOUT пины)
#include "../beacon_state.h"
#include "../diagnostics.h"
#include "../storage/config_parser.h"

// Два DDS-движка, выбор по топологии (фиксируется в setup() по PIN_FREQ_OUT):
//   DDS_TOPO_GPOUT -> vfo_dds  (pll_usb + clk_gpout, GP21/23/24/25)
//   DDS_TOPO_PIO   -> vfo_pdds (pll_sys автотюн + PIO SM, любой GPIO)
//   DDS_TOPO_NONE  -> DDS недоступен, только Si5351
  
// Таблица устройств из board_init (DEVICES.TBL): device_SI[0]==1 — Si5351 найден  
extern uint8_t device_SI[5];  
// Конфигурация железа (SET.TXT), заполняется config_parser  
extern HwConfig hw_cfg;  

DdsTopology active_topology = DDS_TOPO_GPOUT;  // фиксируется в setup()

static const VfoEngine* s_eng = nullptr;   // активный бэкенд  
static uint8_t          s_active = VFO_BACKEND_NONE;  
static bool             s_keyed  = false;  // излучаем ли сейчас  
static uint8_t          s_ntones = 1;      // число тонов текущей сетки
static bool             s_reverse = false; // инверсия сетки тонов (LSB)

  
// ----------------------------------------------------------------------------  
// Попытка поднять конкретный бэкенд  
// ----------------------------------------------------------------------------  
static bool try_backend(uint8_t id) {    
  const VfoEngine* e = nullptr;    
  if (id == VFO_BACKEND_DDS) {    
    // Движок определяется топологией, а не пином на лету —    
    // клоковый профиль уже выбран в setup() и несовместим на ходу.    
    if (active_topology == DDS_TOPO_GPOUT)   e = vfo_engine_dds();    
    else if (active_topology == DDS_TOPO_PIO) e = vfo_engine_pdds();    
    // DDS_TOPO_NONE -> e = nullptr -> DDS-бэкенд недоступен    
  }    
  else if (id == VFO_BACKEND_SI5351) e = vfo_engine_si5351();    
  if (!e) return false;  
  
  if (!e->init()) {  
    diag_count_vfo_error(id);  
    return false;  
  }  
  s_eng = e;  
  s_active = id;  
  rt.active_backend = id;  
  rt.vfo_ready = true;  
  diag_event(id == VFO_BACKEND_DDS ? EV_VFO_DDS_READY : EV_VFO_SI5351_READY, 0);  
  return true;  
}  
  
// ----------------------------------------------------------------------------  
uint8_t vfo_init() {  
  s_eng = nullptr;  
  s_active = VFO_BACKEND_NONE;  
  rt.vfo_ready = false;  
  
  uint8_t want = hw_cfg.vfo_backend;          // 0=AUTO 1=DDS 2=SI5351  
  bool si_present = (device_SI[0] == 1);      // найден при скане и пинг прошёл  
  
  bool ok = false;  
  if (want == 2 || (want == 0 && si_present)) {  
    ok = try_backend(VFO_BACKEND_SI5351);  
    if (!ok && want == 0) ok = try_backend(VFO_BACKEND_DDS);   // AUTO-откат  
  } else {  
    ok = try_backend(VFO_BACKEND_DDS);  
    if (!ok && want == 0 && si_present) ok = try_backend(VFO_BACKEND_SI5351);  
  }  
  
  if (!ok) {  
    s_active = VFO_BACKEND_NONE;  
    rt.active_backend = VFO_BACKEND_NONE;  
    rt.vfo_ready = false;  
    diag_event(EV_VFO_NONE, 0);   // TX запрещён до восстановления  
  }  
  return s_active;  
}  
  
// ----------------------------------------------------------------------------  
bool vfo_prepare_grid(uint64_t base_mHz, uint64_t step_mHz, uint8_t ntones,  
                      bool allow_snap) {  
  if (!s_eng) { Serial.println(F("[VFO] grid: no engine")); return false; }  
  s_ntones = (ntones > 0) ? ntones : 1;
  bool ok = s_eng->prepare_grid(base_mHz, step_mHz, ntones, allow_snap);
  Serial.printf("[VFO] grid: backend=%u ok=%u rev=%u\n",
                s_active, (unsigned)ok, (unsigned)s_reverse);      
  return ok;      
}        
  
bool vfo_key(bool on) {  
  if (!s_eng) return false;  
  if (on) {  
    if (!s_eng->start()) { diag_count_vfo_error(s_active); return false; }  
    s_keyed = true;  
    if (s_reverse && s_ntones > 1) {
      if (!s_eng->set_tone(s_ntones - 1)) {
        diag_count_vfo_error(s_active);
        return false;
      }
    }
  } else {  
    s_eng->stop();  
    s_keyed = false;  
  }  
  return true;  
}  

bool vfo_is_keyed(void) { return s_keyed; }

bool vfo_tone(uint8_t idx) {  
  if (!s_eng || !s_keyed) return false;  
  if (s_reverse && s_ntones > 1 && idx < s_ntones) {
    idx = (s_ntones - 1) - idx;
  }
  if (!s_eng->set_tone(idx)) {  
    diag_count_vfo_error(s_active);  
    return false;   // вызывающий → TX_ABORT  
  }  
  return true;  
}  

  
void vfo_poll() {  
  if (s_eng && s_eng->poll) s_eng->poll();  
}  
  
uint8_t vfo_active_backend() { return s_active; }  
  
bool vfo_is_ready() {  
  if (!s_eng) return false;  
  return s_eng->is_ready();  
}  
  
// ----------------------------------------------------------------------------  
// Runtime-откат: активный бэкенд потерян → резервный.  
// Кадр не продолжается — вызывающий уже сделал TX_ABORT + AMP OFF.  
// ----------------------------------------------------------------------------  
bool vfo_fallback() {  
  uint8_t alt = (s_active == VFO_BACKEND_SI5351) ? VFO_BACKEND_DDS
                                               : VFO_BACKEND_SI5351;
  // Не прыгаем на Si5351, которого нет в таблице устройств
  if (alt == VFO_BACKEND_SI5351 && device_SI[0] != 1) alt = VFO_BACKEND_DDS;
  if (alt == s_active) return false;
  
  if (s_eng) s_eng->stop();
  // Уходим с DDS — отпустить оба движка (no-op, если не поднимался):
  if (s_active == VFO_BACKEND_DDS) {
    vfo_dds_release();       // gpout off + running=false
    vfo_pdds_release();      // SM off + running=false
    vfo_pdds_clk_boost_exit(); // pll_sys -> 133 МГц, vsel -> default 
  }
  s_keyed = false;    
  s_eng = nullptr;    
  s_active = VFO_BACKEND_NONE;    
  rt.vfo_ready = false;    
  
  if (try_backend(alt)) {  
    diag_event(EV_VFO_SWITCH, alt);  
    return true;  
  }  
  diag_event(EV_VFO_NONE, 0);  
  return false;  
}

void vfo_set_narrowband(bool on) {
  if (s_active == VFO_BACKEND_DDS) {
    if (active_topology == DDS_TOPO_GPOUT)   vfo_dds_set_narrowband(on);
    else if (active_topology == DDS_TOPO_PIO) vfo_pdds_set_narrowband(on);
  }
  // Si5351 — narrowband не нужен (дизера нет)
}

void vfo_set_reverse(bool on) { s_reverse = on; }
bool vfo_get_reverse(void)    { return s_reverse; }

