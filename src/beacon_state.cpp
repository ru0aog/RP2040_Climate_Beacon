// ============================================================================  
// beacon_state.cpp — конечный автомат метео-маяка  
// ============================================================================  
  
#include "beacon_state.h"  
#include "diagnostics.h"  
  
// Единственный экземпляр runtime-состояния  
BeaconRuntime rt;  
  
// Флаги запросов (выставляются из callback'ов, обрабатываются автоматом)  
static volatile uint8_t s_tx_stop_req    = 0;   // TxStopReason, 0 = нет запроса  
static volatile uint8_t s_error_req      = 0;   // ErrorSource, 0 = нет запроса  
  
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
  // arg: старший ниббл — откуда, младший — куда (до 16 состояний)  
  
  rt.state = s;  
  rt.state_entered_ms = millis();  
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
  
    // Если шла передача — сначала аварийно гасим ВЧ  
    if (rt.is_transmitting) {  
      rt.last_tx_stop_reason = TX_STOP_VFO_ERROR;  
      rt.is_transmitting = false;  
      diag_event(EV_TX_ABORT, rt.last_tx_stop_reason);  
      // Физическое гашение (AMP OFF, vfo stop) выполнит обработчик  
      // ST_TX_STOP — здесь только фиксируем факт.  
    }  
    beacon_set_state(ST_ERROR_RECOVERY);  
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
  memset(&rt, 0, sizeof(rt));  
  rt.state = ST_IDLE;  
  rt.usb_connected = false;  
  rt.rtc_time_valid = false;  
  rt.vfo_ready = false;  
  rt.sensors_ready = false;  
  rt.is_transmitting = false;  
}  
