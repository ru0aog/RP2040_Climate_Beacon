// ============================================================================  
// beacon_state.cpp — конечный автомат метео-маяка  
// ============================================================================  
  
#include "beacon_state.h"  
#include "diagnostics.h"  
#include "watchdog.h"

// Единственный экземпляр runtime-состояния    
BeaconRuntime rt;    
    
// Флаги запросов (выставляются из callback'ов, обрабатываются автоматом)    
static volatile uint8_t s_tx_stop_req    = 0;   // TxStopReason, 0 = нет запроса    
static volatile uint8_t s_error_req      = 0;   // ErrorSource, 0 = нет запроса    
    
// «Шина занята»: Wire1 принадлежит Si5351 на время TX_PREPARE + TX_ACTIVE.      
// RTC-пинг, датчики и fm_update обязаны пропускать обращения к Wire1,    
// пока флаг поднят — иначе перепривязка пинов ломает транзакции тонов    
// (TX_ABORT arg=2 через ~20–30 с посылки).    
static volatile bool s_i2c_busy = false;    
    
bool beacon_i2c_busy(void) { return s_i2c_busy; }    
  
// ----------------------------------------------------------------------------  
// Имена состояний  
// ----------------------------------------------------------------------------  
static const char* const s_state_names[] = {  
  "INIT", "SELF_TEST", "IDLE", "MEASURE", "LOG_FLUSH",  
  "CONFIG_UPDATE", "TX_PREPARE", "TX_ACTIVE", "TX_STOP",  
  "SLEEP", "ERROR_RECOVERY"  
};  
static_assert(sizeof(s_state_names) / sizeof(s_state_names[0]) == ST_COUNT,  
              "s_state_names не соответствует BeaconState");  
  
// ----------------------------------------------------------------------------  
// API  
// ----------------------------------------------------------------------------  
void beacon_state_init() {  
  memset(&rt, 0, sizeof(rt));  
  rt.state          = ST_INIT;  
  rt.current_task   = -1;  
  rt.active_backend = 0;            // VFO_BACKEND_NONE до первой инициализации  
  rt.state_entered_ms = millis();  
  s_tx_stop_req = 0;  
  s_error_req   = 0;  
}  
  
void beacon_set_state(BeaconState s) {      
  if (s >= ST_COUNT || s == rt.state) return;      
    
  diag_event(EV_STATE_CHANGE, ((uint8_t)rt.state << 4) | (uint8_t)s);      
    
  rt.state = s;      
  rt.state_entered_ms = millis();      
    
  // WD_CH_STATE ловит ЗАСТРЕВАНИЕ в состоянии, а не долгую жизнь в нём.    
  // IDLE, SLEEP и TX_ACTIVE — легальные долгоживущие состояния (часы):    
  // канал suspend'им, иначе watchdog ресетит плату каждые ~128 с без    
  // реальной неисправности. Зависшая передача ловится WD_CH_TX    
  // (дедлайн 500 мс — jtty_service обязан отчитываться каждый символ).    
  // Во всех остальных состояниях канал активен: застревание >120 с = ресет.    
  if (s == ST_IDLE || s == ST_SLEEP || s == ST_TX_ACTIVE) {        
    wd_suspend(WD_CH_STATE);        
  } else {        
    wd_resume(WD_CH_STATE);   // переход в рабочее состояние: снять suspend  
                            // и начать окно дедлайна заново (resume сам  
                            // обновляет last_report_ms)  
  }      
    
  // Wire1 принадлежит Si5351 с момента подготовки сетки до конца посылки:  
  // prepare_grid/si_start пишут по I2C уже в TX_PREPARE — без флага  
  // rtc_poll мог бы перепривязать шину между claim и первой транзакцией.  
  s_i2c_busy = (s == ST_TX_PREPARE || s == ST_TX_ACTIVE);      
}        
  
uint32_t beacon_state_elapsed_ms() {  
  return millis() - rt.state_entered_ms;   // wrap-safe: беззнаковая разность  
}  
  
void beacon_request_tx_stop(uint8_t reason) {  
  if (s_tx_stop_req == 0) s_tx_stop_req = reason;  // фиксируем первую причину  
}  
  
void beacon_request_error(uint8_t source) {  
  if (s_error_req == 0) s_error_req = source;  
}  
  
const char* beacon_state_name(BeaconState s) {  
  return (s < ST_COUNT) ? s_state_names[s] : "UNKNOWN";  
}  
  
// ----------------------------------------------------------------------------  
// Обработка отложенных запросов — вызывается из loop() каждую итерацию  
// ДО диспетчеризации состояний. Приоритет: ошибка > стоп передачи.  
// ----------------------------------------------------------------------------  
void beacon_process_requests() {  
  // 1. Запрос ERROR_RECOVERY — высший приоритет  
  if (s_error_req != 0) {  
    uint8_t src = s_error_req;  
    s_error_req = 0;  
    rt.last_error_source = src;  
  
    // Если шла передача — гашение ВЧ выполнит st_tx_stop():  
    // is_transmitting НЕ снимаем здесь, иначе st_tx_stop() не сработает.  
    if (rt.is_transmitting) {    
      rt.last_tx_stop_reason = TX_STOP_VFO_ERROR;    
      beacon_set_state(ST_TX_STOP);    
    } else {  
      beacon_set_state(ST_ERROR_RECOVERY);    
    }  
    return;    
  }  
  
  // 2. Запрос остановки передачи  
  if (s_tx_stop_req != 0 && rt.state == ST_TX_ACTIVE) {  
    rt.last_tx_stop_reason = s_tx_stop_req;  
    s_tx_stop_req = 0;  
    beacon_set_state(ST_TX_STOP);  
    return;  
  }  
  s_tx_stop_req = 0;   // запрос вне TX_ACTIVE не актуален  
}  

void beacon_init(void) {    
  beacon_state_init();          // полный сброс rt + ST_INIT    
  beacon_set_state(ST_IDLE);    // сразу в IDLE (SELF_TEST пропускаем на этом этапе)    
}  
