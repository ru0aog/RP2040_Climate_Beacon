// ============================================================================  
// vfo.cpp — выбор бэкенда, делегирование вызовов, runtime-откат  
// ============================================================================  
  
#include "vfo.h"    
#include "vfo_1tone.h"   // vfo_1tone_release    
#include "vfo_dds.h"     // vfo_dds_clk_boost_exit    
#include "../beacon_state.h"    
#include "../diagnostics.h"    
#include "../storage/config_parser.h"    
  
// PIO-DDS (vfo_dds) отключён: единственный DDS-движок — vfo_1tone (clk_gpout,  
// GP21) на весь диапазон, включая FSK. Модуль vfo_dds остаётся в дереве,  
// но в маршрутизации не участвует.  
  
// Таблица устройств из board_init (DEVICES.TBL): device_SI[0]==1 — Si5351 найден  
extern uint8_t device_SI[5];  
// Конфигурация железа (SET.TXT), заполняется config_parser  
extern HwConfig hw_cfg;  
  
static const VfoEngine* s_eng = nullptr;   // активный бэкенд  
static uint8_t          s_active = VFO_BACKEND_NONE;  
static bool             s_keyed  = false;  // излучаем ли сейчас  
  
// ----------------------------------------------------------------------------  
// Попытка поднять конкретный бэкенд  
// ----------------------------------------------------------------------------  
static bool try_backend(uint8_t id) {  
  const VfoEngine* e = nullptr;  
  if (id == VFO_BACKEND_DDS)        e = vfo_engine_dds();  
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
bool vfo_prepare_grid(uint64_t base_mHz, uint64_t step_mHz, uint8_t ntones) {        
  if (!s_eng) { Serial.println(F("[VFO] grid: no engine")); return false; }        
    
  // DDS-бэкенд один — vfo_1tone (clk_gpout) на весь диапазон, включая FSK.  
  // Мультитон (ntones>1) должен поддерживаться в dds_eng_prepare_grid —  
  // см. доработку vfo_1tone.cpp (таблица тонов + солвер сетки).  
  bool ok = s_eng->prepare_grid(base_mHz, step_mHz, ntones);      
  Serial.printf("[VFO] grid: backend=%u ok=%u\n", s_active, (unsigned)ok);      
  return ok;      
}        
  
bool vfo_key(bool on) {  
  if (!s_eng) return false;  
  if (on) {  
    if (!s_eng->start()) { diag_count_vfo_error(s_active); return false; }  
    s_keyed = true;  
  } else {  
    s_eng->stop();  
    s_keyed = false;  
  }  
  return true;  
}  
  
bool vfo_tone(uint8_t idx) {  
  if (!s_eng || !s_keyed) return false;  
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
  // Уходим с DDS — снять boost обоих модулей (no-op, если не поднимался):    
  //   vfo_1tone_release      — gpout off + running=false (clk_gpout-бэкенд)    
  //   vfo_dds_clk_boost_exit — pll_sys -> номинал 133 МГц (PIO-DDS)    
  if (s_active == VFO_BACKEND_DDS) {      
    vfo_1tone_release();       // gpout off + running=false  
    vfo_dds_clk_boost_exit();  // no-op, если PIO-DDS не поднимался — оставить  
                               // на случай ручного запуска PDDS из консоли  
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
