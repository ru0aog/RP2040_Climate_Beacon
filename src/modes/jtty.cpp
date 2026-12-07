// ============================================================================  
// jtty.cpp — мода JTTY под контракт Mode (неблокирующая передача)  
// Расписание символов: t_n = t0 + n·symbol_us, wrap-safe через time_us_64().  
// ============================================================================  
  
#include "mode_iface.h"  
#include "jtty_codec.h"  
#include "../vfo/vfo_iface.h"  
#include "../vfo/vfo.h"  
#include "../diagnostics.h"  
#include "../beacon_state.h"  
  
// Дедлайн для Si5351-бэкенда (объявлен в vfo_si5351.cpp)  
extern void vfo_si5351_set_deadline(uint64_t t_boundary_us);  
  
// ----------------------------------------------------------------------------  
// Состояние сеанса  
// ----------------------------------------------------------------------------  
static uint8_t  s_tones[JTTY_NSYMS * JTTY_MAX_FRAMES];  // до 16×59 = 944 байта    
static uint16_t s_total;                  // всего символов  
static uint16_t s_pos;                    // текущий символ  
static uint64_t s_t0;                     // время старта, мкс  
static bool     s_finished;  
  
// ----------------------------------------------------------------------------  
static const ModeDesc s_desc = {  
  .id              = MODE_JTTY,  
  .ntones          = JTTY_NTONES,  
  .step_mHz        = JTTY_STEP_MHZ,  
  .symbol_us       = JTTY_SYMBOL_US,  
  .narrowband      = true,  
  .max_msg_len     = JTTY_MAX_MSG,  
  .base_offset_mHz = 0,  
};  
  
static const ModeDesc* jtty_desc(void) { return &s_desc; }  
  
// ----------------------------------------------------------------------------  
// Кодирование: текст → кадры → плоский массив тонов  
// ----------------------------------------------------------------------------  
static uint16_t jtty_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {  
  JttyFrameList fl;  
  if (!jtty_pack_message(msg, &fl, 0, -1)) return 0;  
  
  uint16_t total = (uint16_t)fl.nframes * JTTY_NSYMS;  
  if (total > buf_size) return 0;  
  
  for (uint8_t f = 0; f < fl.nframes; f++) {  
    jtty_payload_to_tones(fl.frames[f], &tones[f * JTTY_NSYMS]);
  }  
  return total;  
}  
  
// ----------------------------------------------------------------------------  
static void jtty_start(uint64_t t0_us) {  
  s_t0       = t0_us;  
  s_pos      = 0;  
  s_finished = (s_total == 0);  
}  
  
// ----------------------------------------------------------------------------  
// Сервис: выдать символ, чей слот наступил.    
// Просроченные слоты ПРОПУСКАЕМ, а не догоняем: выдача нескольких тонов    
// подряд за миллисекунды схлопывает символы — на слух это «рванина».    
// Пропущенный символ для декодера — короткий фейд, лучше чем сжатый.    
// ----------------------------------------------------------------------------    
static bool jtty_service(void) {    
  if (s_finished) return true;    
    
  uint64_t now = time_us_64();    
    
  // Пропуск слотов, которые уже ушли в прошлое (просадка loop).    
  // Оставляем запас ~полсимвола: если до конца слота меньше —    
  // переключение всё равно опоздает, тон выйдет укороченным.    
  while (s_pos < s_total) {    
    uint64_t t_slot = s_t0 + (uint64_t)s_pos * JTTY_SYMBOL_US;    
    if (now < t_slot + JTTY_SYMBOL_US / 2) break;  // слот актуален    
    s_pos++;                                       // слот просрочен — пропуск    
  }    
    
  if (s_pos >= s_total) { s_finished = true; return true; }    
    
  uint64_t t_slot = s_t0 + (uint64_t)s_pos * JTTY_SYMBOL_US;    
  if (now < t_slot) return true;                   // слот ещё не наступил    
    
  // Для Si5351: граница следующего слота — дедлайн переключения    
  if (vfo_active_backend() == VFO_BACKEND_SI5351) {    
    vfo_si5351_set_deadline(t_slot + JTTY_SYMBOL_US);    
  }    
    
  if (!vfo_tone(s_tones[s_pos])) {    
    diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);    
    return false;                                  // → TX_ABORT    
  }    
  s_pos++;    
    
  if (s_pos >= s_total) s_finished = true;    
  return true;    
}    
  
static void jtty_abort(void) { s_finished = true; }  
static bool jtty_is_finished(void) { return s_finished; }  
  
// ----------------------------------------------------------------------------  
// Внешний стык: загрузка сообщения перед start()  
// ----------------------------------------------------------------------------  
bool jtty_load_message(const char* msg) {  
  s_total = jtty_encode(msg, s_tones, sizeof(s_tones));  
  return s_total > 0;  
}  
  
// ----------------------------------------------------------------------------  
static const Mode s_jtty = {  
  .desc        = jtty_desc,  
  .encode      = jtty_encode,  
  .start       = jtty_start,  
  .service     = jtty_service,  
  .abort       = jtty_abort,  
  .is_finished = jtty_is_finished,  
};  
  
const Mode* mode_jtty(void) { return &s_jtty; }  
