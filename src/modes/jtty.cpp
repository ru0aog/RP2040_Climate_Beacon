// ============================================================================
// src/modes/jtty.cpp — реализация покадровой передачи 4-FSK JTTY и эхо OLED
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "mode_iface.h"  
#include "jtty_codec.h"  
#include "../vfo/vfo_iface.h"  
#include "../vfo/vfo.h"  
#include "../diagnostics.h"  
#include "../beacon_state.h"  
#include "../disp/disp.h"          // disp_putc — эхо текста на OLED
#include "../led.h"                // led_tx — TX-индикатор на [PIN_LED]
#include "../ui/gui_status.h"      // gui_status_set_char — телеметрия [ST]

// Дедлайн для Si5351-бэкенда (объявлен в vfo_si5351.cpp)  
extern void vfo_si5351_set_deadline(uint64_t t_boundary_us);  
  
// ----------------------------------------------------------------------------  
// Состояние сеанса (в общем буфере g_mode_scratch)
// ----------------------------------------------------------------------------  
#define s_tones ((uint8_t*)(g_mode_scratch + 0))
static uint16_t s_total;                  // всего символов  
static uint16_t s_pos;                    // текущий символ  
static uint64_t s_t0;                     // время старта, мкс  
static bool     s_finished;  
static char     s_msg[JTTY_MAX_MSG + 1];  // исходный текст для поатомного вывода на OLED
static uint16_t s_msg_off;                // текущее смещение в s_msg
  
// ----------------------------------------------------------------------------  
static const ModeDesc s_desc = {
  .id              = MODE_JTTY,
  .ntones          = JTTY_NTONES,
  .step_mHz        = JTTY_STEP_MHZ,
  .symbol_us       = JTTY_SYMBOL_US,
  .narrowband      = false,
  .max_msg_len     = JTTY_MAX_MSG,
  .base_offset_mHz = 0,
};

static const ModeDesc* jtty_desc(void) { return &s_desc; }

// ----------------------------------------------------------------------------
// Кодирование: текст → кадры → плоский массив тонов
// ----------------------------------------------------------------------------
static uint16_t jtty_encode(const char* msg, uint8_t* tones, uint16_t buf_size) {
  JttyFrameList* fl = (JttyFrameList*)(g_mode_scratch + 4096);
  if (!jtty_pack_message(msg, fl, 0, -1)) return 0;

  uint16_t total = (uint16_t)fl->nframes * JTTY_NSYMS;
  if (total > buf_size) return 0;
  
  for (int f = 0; f < fl->nframes; f++) {
    jtty_payload_to_tones(fl->frames[f], &tones[f * JTTY_NSYMS]);
  }  
  return total;  
}  
  
// ----------------------------------------------------------------------------  
static void jtty_start(uint64_t t0_us) {  
  s_t0       = t0_us;  
  s_pos      = 0;  
  s_msg_off  = 0;  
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
    
  if (s_pos >= s_total) { s_finished = true; led_tx(false); return true; }
    
  uint64_t t_slot = s_t0 + (uint64_t)s_pos * JTTY_SYMBOL_US;    
  if (now < t_slot) return true;                   // слот ещё не наступил    
    
  // Для Si5351: граница следующего слота — дедлайн переключения    
  if (vfo_active_backend() == VFO_BACKEND_SI5351) {    
    vfo_si5351_set_deadline(t_slot + JTTY_SYMBOL_US);    
  }    
  
  bool frame_start = ((s_pos % JTTY_NSYMS) == 0);

  if (!vfo_tone(s_tones[s_pos])) {    
    diag_event(EV_TX_ABORT, TX_STOP_VFO_ERROR);    
    led_tx(false);
    return false;                                  // → TX_ABORT    
  }    

  if (frame_start) {  
    led_tx(true);                                  // первый атом кадра — вспышка  
    gui_status_set_char(0,  
                        (uint16_t)(s_pos / JTTY_NSYMS),  
                        (uint16_t)(s_total / JTTY_NSYMS));  
    // Поатомный вывод на OLED после точного фронта 1-го символа кадра
    for (uint8_t k = 0; k < 4 && s_msg[s_msg_off]; k++) {
      uint8_t b = (uint8_t)s_msg[s_msg_off++];
      disp_putc((char)b);
      if ((b == 0xD0 || b == 0xD1) && s_msg[s_msg_off]) {
        disp_putc(s_msg[s_msg_off++]);             // 2-й байт UTF-8 кириллицы
      }
    }
    disp_tx_slot_us(JTTY_SYMBOL_US);               // разрешить 1 страницу OLED внутри 32 мс слота
  }  

  s_pos++;    

  if (s_pos % JTTY_NSYMS == 0) led_tx(false);      // кадр закончен — гасим 
  if (s_pos >= s_total) { s_finished = true; led_tx(false); }
  return true;
}

static void jtty_abort(void) { s_finished = true; led_tx(false); }
static bool jtty_is_finished(void) { return s_finished; }  
  
// ----------------------------------------------------------------------------  
// Внешний стык: загрузка сообщения перед start()  
// ----------------------------------------------------------------------------  
bool jtty_load_message(const char* msg) {  
  if (!msg) return false;
  strncpy(s_msg, msg, JTTY_MAX_MSG);
  s_msg[JTTY_MAX_MSG] = 0;
  s_total = jtty_encode(msg, s_tones, JTTY_NSYMS * JTTY_MAX_FRAMES);  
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
