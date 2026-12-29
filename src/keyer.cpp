// ============================================================================  
// src/keyer.cpp — автомат кейера  
// Неблокирующий FSM, шаг 1 мс. Выход: vfo_key + pin_amp_act + PWM-сидетон.  
// Память педалей: dit/dah memory защёлкиваются по фронту внутри элемента;  
// squeeze memory — отдельно (для Iambic B финальный элемент).  
// ============================================================================  
  
#include "keyer.h"    
#include "config.h"    
#include "beacon_state.h"    
#include "diagnostics.h"    
#include "led.h"                     // led_tx    
#include "power.h"                   // power_set_amp, power_set_si, power_set_subband
#include "storage/config_parser.h"   // hw_cfg
#include "watchdog.h"
#include "vfo/vfo.h"    
#include "vfo/vfo_dds.h"             // vfo_dds_release    
#include "vfo/vfo_pdds.h"            // vfo_pdds_release, vfo_pdds_clk_boost_exit    
#include "pico/time.h"               // add_repeating_timer_ms

// --- режимы -----------------------------------------------------------------  
enum { KM_OFF=0, KM_IAMBIC_A, KM_IAMBIC_B, KM_STRAIGHT, KM_BUG, KM_ULTIMATIC, KM_PLAIN };  
  
// --- состояние автомата -----------------------------------------------------  
enum KState : uint8_t {  
  KS_IDLE = 0,        // нет сессии  
  KS_ACQUIRE,         // ждём освобождения тракта (стоп задачи расписания)  
  KS_ELEMENT,         // отыгрываем элемент (key down)  
  KS_SPACE,           // межэлементная пауза (key up)  
  KS_WORD_SPACE       // межзнаковая пауза — окно для памяти педалей  
};  
  
static volatile uint8_t s_mode;    
static volatile uint8_t s_wpm;    
// s_st/s_phase_end/s_dash/s_key_down читаются и пишутся из IRQ-таймера —    
// volatile обязателен, иначе poll может работать с закэшированной копией    
static volatile KState   s_st = KS_IDLE;    
static uint32_t          s_next_ms;       // момент следующего шага FSM (только poll)    
static volatile uint32_t s_phase_end;     // конец текущего элемента/паузы    
static volatile bool     s_dash;          // текущий элемент — тире?    
static volatile bool     s_key_down;      // физическое состояние выхода    
    
// педали: уровни после антидребезга + память    
// уровни и память читает IRQ (next_element, Iambic B, bug-тире) — volatile    
static volatile bool  s_dit_lvl, s_dah_lvl;    
static volatile bool  s_dit_mem, s_dah_mem;   // element memory (фронт внутри элемента)    
  
// ISR: последний сырой уровень и время последнего перехода.  
// Дебаунс — в poll: уровень принимается после 3 мс стабильности.  
static volatile bool     s_dit_isr_raw, s_dah_isr_raw;  
static volatile uint32_t s_dit_isr_t, s_dah_isr_t;  
static int8_t            s_dit_pin = -1, s_dah_pin = -1;   // привязанные пины  
static volatile bool s_squeeze_mem;       // squeeze memory для Iambic B (IRQ читает/пишет)    
static volatile bool s_last_dash;         // чередование в squeeze (IRQ пишет)    
static volatile bool s_last_paddle_dash;  // plain/ultimatic: последняя нажатая (poll пишет, IRQ читает)  
  
// Время удержания тракта ключа в «горячей» готовности после последнего знака (мс).
// Пока таймер не истёк, УМ и реле ФНЧ не отключаются — отклик на нажатие мгновенный (< 1 мс).
static const uint32_t KEY_TAIL_MS = 2500UL; // 2.5 секунды (можно задать 1500..5000 мс)

// сессия TX  
static bool     s_tx_own;         // мы держим TX_OWNER_KEY  
static uint32_t s_tail_until_ms;  // дедлайн горячего удержания тракта (0 = не активен)
static uint32_t s_subband_freq;   // частота, на которую уже выставлены реле ФНЧ
static uint32_t s_down_since;     // начало непрерывного нажатия (сторож)  
static bool     s_wd_latch;       // сторож сработал — ждём отпускания обеих  
  
// IRQ-таймер ставит фронты элементов с точностью ~мкс (как у CW).  
// tx_end() из IRQ вызывать нельзя (tone/led/beacon_tx_release) — только флаг.  
static volatile bool     s_tx_end_req;  
static repeating_timer_t s_key_timer;  
  
// сидетон  
static int      s_tone_pin = -1;  
static uint16_t s_tone_hz;  
  
// последняя CW-частота и активная частота ключа (для валкодера)
static uint32_t s_last_cw_freq = 0;  
static uint32_t s_active_freq  = 0;
static uint32_t s_grid_freq    = 0;  
static uint32_t s_prep_due_ms  = 0; // дедлайн отложенного расчёта сетки VFO (10 с после остановки валкодера)

// аппаратный переключатель режимов [PIN_MODE_SW] (LOW на GND = принудительный CW-TX)
// и программный режим s_prog_mode (BEACON / CW / APRS при PIN_MODE_SW == HIGH или -1)
static int8_t    s_mode_sw_pin  = -1;
static bool      s_cw_tx_active = false;  // подтверждённое состояние тумблера (true = LOW = CW-TX)
static bool      s_mode_sw_raw  = false;
static uint32_t  s_mode_sw_t    = 0;
static SysOpMode s_prog_mode    = SYS_MODE_BEACON;

void keyer_note_cw_freq(uint32_t hz) {  
  s_last_cw_freq = hz;  
  if (!hw_cfg.key_freq_hz && !s_active_freq) s_active_freq = hz;
  s_grid_freq = 0;              // CW-задача перестроила VFO — кэш невалиден  
}  

static void tx_release_hot(void); // forward decl

bool sysmode_is_hw_locked(void) {
  return (s_mode_sw_pin >= 0) && s_cw_tx_active;
}

SysOpMode sysmode_get(void) {
  if (sysmode_is_hw_locked()) return SYS_MODE_CW;
  return s_prog_mode;
}

bool sysmode_set(SysOpMode m) {
  if (m > SYS_MODE_APRS) return false;
  if (sysmode_is_hw_locked()) return false; // тумблер LOW принудительно держит ТЛГ
  if (s_prog_mode == m) return true;
  s_prog_mode = m;
  if (m == SYS_MODE_CW) {
    uint32_t f0 = keyer_get_freq_hz();
    if (f0) { power_set_subband(f0); s_subband_freq = f0; }
    s_prep_due_ms = millis() + 10000UL;
    if (rt.is_transmitting && rt.tx_owner != TX_OWNER_KEY) {
      beacon_request_tx_stop(TX_STOP_KEY);
    }
  } else {
    if (s_key_down || s_tx_own) tx_release_hot();
    s_dit_lvl = s_dah_lvl = false;
    s_dit_mem = s_dah_mem = s_squeeze_mem = false;
    power_subband_off();
    s_subband_freq = 0;
    if (m == SYS_MODE_APRS && rt.is_transmitting) {
      beacon_request_tx_stop(TX_STOP_CMD);
    }
  }
  return true;
}

bool keyer_cw_tx_mode(void) {
  return sysmode_get() == SYS_MODE_CW;
}

bool sysmode_aprs_mode(void) {
  return sysmode_get() == SYS_MODE_APRS;
}

bool keyer_locked_by_beacon_mode(void) {
  SysOpMode cur = sysmode_get();
  if (cur == SYS_MODE_APRS) return true;
  return (s_mode_sw_pin >= 0) && (cur == SYS_MODE_BEACON);
}

uint32_t keyer_get_freq_hz(void) {
  if (s_active_freq) return s_active_freq;
  if (hw_cfg.key_freq_hz) return hw_cfg.key_freq_hz;
  if (s_last_cw_freq) return s_last_cw_freq;
  return hw_cfg.panel_freq_hz;
}

void keyer_set_freq_hz(uint32_t hz) {
  if (hz < 8000UL || hz > 256000000UL) return;
  s_active_freq = hz;
  s_grid_freq = 0;              // сетка будет пересчитана через 10 с после остановки валкодера
  if (keyer_cw_tx_mode() || s_tx_own) {
    power_set_subband(hz);
    s_subband_freq = hz;
    s_prep_due_ms = millis() + 10000UL;
  }
}

uint16_t keyer_tone_hz(void) {
  return s_tone_hz ? s_tone_hz : hw_cfg.key_tone_hz;
}

void keyer_set_tone_hz(uint16_t hz) {
  s_tone_hz = constrain(hz, 200, 2000);
}

void keyer_status_lines(char* line0, size_t len0, char* line1, size_t len1) {
  if (!line0 || !len0 || !line1 || !len1) return;
  uint32_t f = keyer_get_freq_hz();
  uint32_t mhz = f / 1000000UL;
  uint32_t khz = (f / 1000UL) % 1000UL;
  uint32_t hz  = f % 1000UL;
  snprintf(line0, len0, "%s KEY %2lu.%03lu.%03lu",
           s_key_down ? " TX" : "OFF",
           (unsigned long)mhz, (unsigned long)khz, (unsigned long)hz);
  snprintf(line1, len1, "%2u WPM   ST:%4u Hz",
           (unsigned)s_wpm, (unsigned)keyer_tone_hz());
}
  
// ----------------------------------------------------------------------------  
// Утилиты  
// ----------------------------------------------------------------------------  
static uint16_t dot_ms(void)  { return 1200 / s_wpm; }  
static uint16_t elem_ms(bool dash) {  
  uint32_t d = dot_ms();  
  uint32_t e = dash ? 3*d : d;  
  return (uint16_t)(e * hw_cfg.key_weight / 100);   // weight: удлиняем/укорачиваем элемент  
}  
static uint16_t space_ms(void) {  
  // элемент+пауза = 2*dot (точка) / 4*dot (тире).  
  // При весе w элемент = e*w/100 → пауза = d + e*(100-w)/100, но не короче dot/2.  
  uint32_t d = dot_ms();  
  uint32_t e = s_dash ? 3*d : d;  
  int32_t  sp = (int32_t)d + (int32_t)e * (100 - (int32_t)hw_cfg.key_weight) / 100;  
  if (sp < (int32_t)d / 2) sp = d / 2;  
  return (uint16_t)sp;  
}  
  
static void tone_on(void)  { if (s_tone_pin >= 0) tone(s_tone_pin, s_tone_hz); }  
static void tone_off(void) { if (s_tone_pin >= 0) noTone(s_tone_pin); }  
  
static void key_hw(bool on) {    
  if (on == s_key_down) return;    
  s_key_down = on;    
  vfo_key(on);    
  led_tx(on);
  if (on) tone_on(); else tone_off();    
}    
  
static uint8_t next_element(void);   // forward decl — используется в key_timer_cb  
  
// IRQ 1 мс: только фронты несущей — vfo_key() → pindirs, ISR-безопасно.  
// Сидетон (tone) здесь НЕ трогаем — он идёт через key_hw() в poll с джиттером,  
// на RF это не влияет. next_element/space_ms/elem_ms — чистая математика  
// над static-переменными, безопасны в IRQ.  
static bool key_timer_cb(repeating_timer_t* t) {  
  (void)t;  
  uint32_t now = millis();  
  if (s_st == KS_ELEMENT && (int32_t)(now - s_phase_end) >= 0) {  
    if (!(s_mode == KM_BUG && s_dah_lvl)) { s_key_down = false; vfo_key(false); led_tx(false); }  
    s_phase_end = now + space_ms();  
    s_st = KS_SPACE;  
  } else if (s_st == KS_SPACE && (int32_t)(now - s_phase_end) >= 0) {  
    uint8_t el = next_element();  
    if (el) {  
      s_dash = (el == 2);  
      s_key_down = true; vfo_key(true); led_tx(true);  
      s_phase_end = now + elem_ms(s_dash);  
      s_st = KS_ELEMENT;  
    } else if (s_mode == KM_IAMBIC_B && s_squeeze_mem &&  
               !s_dit_lvl && !s_dah_lvl) {  
      s_squeeze_mem = false;  
      s_dash = !s_last_dash;  
      s_last_dash = s_dash;  
      s_key_down = true; vfo_key(true); led_tx(true);  
      s_phase_end = now + elem_ms(s_dash);  
      s_st = KS_ELEMENT;  
    } else if (s_mode == KM_BUG && s_dah_lvl) {  
      s_squeeze_mem = false;  
      s_st = KS_IDLE;  
    } else {    
      s_squeeze_mem = false;    
      s_tx_end_req = true;              // tx_end() — в poll, не в IRQ    
      s_st = KS_IDLE;                   // не крутим эту ветку до обработки флага    
    }    
  }  
  return true;  
}  

// ISR педалей: фиксируем КАЖДЫЙ переход (уровень + время).  
// Фильтрации здесь нет — отклонённый фронт терял бы конечное состояние  
// и залипал педаль. Дебаунс по стабильности — в keyer_poll().  
static void key_isr(int8_t pin, volatile bool* raw, volatile uint32_t* t) {  
  *raw = (digitalRead(pin) == LOW);  
  *t   = millis();  
}  
static void dit_isr(void) { key_isr(hw_cfg.pin_key_dit, &s_dit_isr_raw, &s_dit_isr_t); }  
static void dah_isr(void) { key_isr(hw_cfg.pin_key_dah, &s_dah_isr_raw, &s_dah_isr_t); }  
  
// ----------------------------------------------------------------------------  
// Сессия TX: захват/освобождение тракта  
// ----------------------------------------------------------------------------  
static void tx_release_hot(void) {
  key_hw(false);
  if (s_tx_own) {
    power_set_amp(false);
    if (!keyer_cw_tx_mode()) {
      power_subband_off();
      s_subband_freq = 0;
    }
    if (vfo_active_backend() == VFO_BACKEND_DDS) power_set_si(false);
    led_tx(false);
    rt.is_transmitting = false;
    beacon_tx_release(TX_OWNER_KEY);
    s_tx_own = false;
  }
  s_tail_until_ms = 0;
  s_dit_mem = s_dah_mem = s_squeeze_mem = false;
  s_st = KS_IDLE;
}

static void tx_begin(void) {  
  uint32_t f = keyer_get_freq_hz();  
  if (!f) {                                   // нет частоты — нечего ключить  
    s_st = KS_IDLE;  
    return;  
  }  

  // Если тракт уже прогрет (горячее удержание) и частота не менялась — стартуем за 0 мс!
  if (s_tx_own && s_grid_freq == f) {
    s_tail_until_ms = millis() + KEY_TAIL_MS;
    return;
  }

  if (!s_tx_own) {
    if (rt.is_transmitting) {  
      // конфликт с расписанием: снимаем задачу, ждём release в KS_ACQUIRE  
      beacon_request_tx_stop(TX_STOP_KEY);  
      s_st = KS_ACQUIRE;  
      return;  
    }  
    if (!beacon_tx_acquire(TX_OWNER_KEY)) { s_st = KS_ACQUIRE; return; }  
  }

  if (s_grid_freq != f) {
    if (vfo_active_backend() == VFO_BACKEND_SI5351) power_set_si(true);
    if (!vfo_prepare_grid((uint64_t)f * 1000ULL, 0, 1, true)) {  
      diag_count_vfo_error(vfo_active_backend());  
      if (!s_tx_own) beacon_tx_release(TX_OWNER_KEY);  
      s_st = KS_IDLE;  
      return;  
    }  
    vfo_key(false);
    s_grid_freq = f;  
  }
  s_prep_due_ms = 0;

  // В режиме ТЛГ реле ДПФ/ФНЧ уже включено при входе в режим; если тумблер не назначен — ставим здесь
  if (!keyer_cw_tx_mode() && s_subband_freq != f) {
    power_set_subband(f);
    s_subband_freq = f;
  }
  if (vfo_active_backend() == VFO_BACKEND_SI5351) power_set_si(true);
  power_set_amp(true);
  rt.is_transmitting = true;          // планировщик видит тракт занятым    
  s_tx_own = true;    
  s_tail_until_ms = millis() + KEY_TAIL_MS;
}    
  
static void tx_end(void) {  
  key_hw(false);                          // гасим несущую и пищалку, но УМ и ФНЧ держим в хвосте!
  if (s_tx_own) {
    s_tail_until_ms = millis() + KEY_TAIL_MS;
  }
  s_dit_mem = s_dah_mem = s_squeeze_mem = false;
  s_st = KS_IDLE;
}  
  
// ----------------------------------------------------------------------------  
// Выбор следующего элемента по режиму  
// ----------------------------------------------------------------------------  
// возвращает: 0=нет элемента, 1=точка, 2=тире  
static uint8_t next_element(void) {  
  bool dit = s_dit_lvl || s_dit_mem;  
  bool dah = s_dah_lvl || s_dah_mem;  
  s_dit_mem = s_dah_mem = false;  
  
  switch (s_mode) {  
    case KM_STRAIGHT: return 0;                       // обрабатывается отдельно  
    case KM_BUG:  
      if (dit) return 1;                              // точки автоматом  
      return 0;                                       // тире — рукой (straight-ветка)  
    case KM_ULTIMATIC:  
      if (dit && dah) return s_last_paddle_dash ? 2 : 1;  // последняя нажатая  
      if (dit) return 1;  
      if (dah) return 2;  
      return 0;  
    case KM_PLAIN:  
      if (dit && dah) return s_last_paddle_dash ? 2 : 1;  // приоритет последней  
      if (dit) return 1;  
      if (dah) return 2;  
      return 0;  
    default:  // iambic A/B  
      if (dit && dah) { s_last_dash = !s_last_dash; return s_last_dash ? 2 : 1; }  
      if (dit) { s_last_dash = false; return 1; }  
      if (dah) { s_last_dash = true;  return 2; }  
      return 0;  
  }  
}  
  
// ----------------------------------------------------------------------------  
// API  
// ----------------------------------------------------------------------------  
void keyer_init(void) {    
  // повторный вызов из st_config_update: активную сессию закрываем корректно    
  if (s_tx_own) tx_release_hot();    
  tone_off();                              // сидетон не должен залипать    
  s_st = KS_IDLE;    
  s_key_down = false;    
  s_dit_lvl = s_dah_lvl = false;  
  s_dit_mem = s_dah_mem = s_squeeze_mem = false;  
  s_last_dash = s_last_paddle_dash = false;  
  s_phase_end = 0;  
  s_down_since = 0;  
  s_wd_latch = false;  
  s_grid_freq = 0;                        // конфиг мог сменить частоту/бэкенд  
  
  s_mode = hw_cfg.key_mode;  
  s_wpm  = constrain(hw_cfg.key_wpm, 5, 60);   // KEY_WPM=0 → деление на ноль в dot_ms()  
  s_tone_pin = hw_cfg.pin_key_tone;  
  s_tone_hz  = hw_cfg.key_tone_hz;  
  if (hw_cfg.key_freq_hz) s_active_freq = hw_cfg.key_freq_hz;
  else if (!s_active_freq) s_active_freq = hw_cfg.panel_freq_hz;

  // Инициализация тумблера [PIN_MODE_SW] (LOW на GND = CW-TX, HIGH = Маяк)
  s_mode_sw_pin = hw_cfg.pin_mode_sw;
  if (s_mode_sw_pin >= 0) {
    pinMode(s_mode_sw_pin, INPUT_PULLUP);
    s_mode_sw_raw  = (digitalRead(s_mode_sw_pin) == LOW);
    s_cw_tx_active = s_mode_sw_raw;
    s_mode_sw_t    = millis();
    if (s_cw_tx_active) {
      uint32_t f0 = keyer_get_freq_hz();
      if (f0) { power_set_subband(f0); s_subband_freq = f0; }
      s_prep_due_ms = millis() + 10000UL;
    } else {
      power_subband_off();
      s_subband_freq = 0;
    }
    Serial.printf("[MODE_SW] pin=%d -> режим %s\n",
                  (int)s_mode_sw_pin, s_cw_tx_active ? "CW-TX" : "BEACON");
  } else {
    s_cw_tx_active = false;
  }
  
  // педали на прерываниях: фронты защёлкиваются в ISR, опрос loop их не теряет.  
  // Сначала отцепляем СТАРЫЕ пины — иначе при смене/отключении пина в конфиге  
  // чужой ISR продолжит писать в s_*_isr_raw и даст фантомные нажатия.  
  if (s_dit_pin >= 0) { detachInterrupt(digitalPinToInterrupt(s_dit_pin)); s_dit_pin = -1; }  
  if (s_dah_pin >= 0) { detachInterrupt(digitalPinToInterrupt(s_dah_pin)); s_dah_pin = -1; }  
  s_dit_isr_raw = s_dah_isr_raw = false;  
  s_dit_isr_t = s_dah_isr_t = 0;  
  
  if (hw_cfg.pin_key_dit >= 0) {  
    pinMode(hw_cfg.pin_key_dit, INPUT_PULLUP);  
    s_dit_isr_raw = (digitalRead(hw_cfg.pin_key_dit) == LOW);  
    s_dit_pin = hw_cfg.pin_key_dit;  
    attachInterrupt(digitalPinToInterrupt(s_dit_pin), dit_isr, CHANGE);  
  }  
  if (hw_cfg.pin_key_dah >= 0) {  
    pinMode(hw_cfg.pin_key_dah, INPUT_PULLUP);  
    s_dah_isr_raw = (digitalRead(hw_cfg.pin_key_dah) == LOW);  
    s_dah_pin = hw_cfg.pin_key_dah;  
    attachInterrupt(digitalPinToInterrupt(s_dah_pin), dah_isr, CHANGE);  
  }  
  // фронты элементов — из аппаратного таймера, не из loop()  
  static bool timer_started = false;  
  if (!timer_started) {  
    timer_started = true;  
    add_repeating_timer_ms(-1, key_timer_cb, NULL, &s_key_timer);  
  }  
  if (s_mode && hw_cfg.pin_key_dit >= 0)  
    Serial.printf("[KEY] mode=%u wpm=%u\n", s_mode, s_wpm);    
}    
  
void keyer_set_mode(uint8_t m) {    
  if (m > 6) return;    
  if (s_tx_own) tx_release_hot();    
  tone_off();    
  s_mode = m;  
  s_dit_mem = s_dah_mem = s_squeeze_mem = false;  
  s_dit_lvl = s_dah_lvl = s_wd_latch = false;  
  Serial.printf("[KEY] mode=%u\n", m);  
}  
  
void keyer_set_wpm(uint8_t wpm) {  
  s_wpm = constrain(wpm, 5, 60);  
}  
uint8_t keyer_mode(void) { return s_mode; }  
uint8_t keyer_wpm(void)  { return s_wpm; }  
bool keyer_paddle(void)  { return s_dit_lvl || s_dah_lvl; }  
bool keyer_tx(void)      { return s_tx_own; }  
  
// ----------------------------------------------------------------------------  
// Главный опрос — шаг 1 мс  
// ----------------------------------------------------------------------------  
void keyer_poll(void) {    
  uint32_t now = millis();  
  if ((int32_t)(now - s_next_ms) < 0) return;  
  s_next_ms = now + 1;  

  // Опрос тумблера режимов [PIN_MODE_SW] с антидребезгом 40 мс
  if (s_mode_sw_pin >= 0) {
    bool raw_low = (digitalRead(s_mode_sw_pin) == LOW);
    if (raw_low != s_mode_sw_raw) {
      s_mode_sw_raw = raw_low;
      s_mode_sw_t   = now;
    } else if (raw_low != s_cw_tx_active && (uint32_t)(now - s_mode_sw_t) >= 40) {
      s_cw_tx_active = raw_low;
      Serial.printf("[MODE_SW] переключён в режим %s\n",
                    s_cw_tx_active ? "CW-TX (ключ)" : "BEACON (маяк)");
      if (s_cw_tx_active) {
        // Перешли в аппаратный режим CW-передатчика: заранее выставляем реле ФНЧ на рабочую частоту
        uint32_t f0 = keyer_get_freq_hz();
        if (f0) { power_set_subband(f0); s_subband_freq = f0; }
        s_prep_due_ms = millis() + 10000UL;
        if (rt.is_transmitting && rt.tx_owner != TX_OWNER_KEY) {
          beacon_request_tx_stop(TX_STOP_KEY);
        }
      } else {
        // Тумблер отпущен в HIGH: возвращаемся к программному режиму s_prog_mode
        if (s_prog_mode != SYS_MODE_CW) {
          if (s_key_down || s_tx_own) tx_release_hot();
          s_dit_lvl = s_dah_lvl = false;
          s_dit_mem = s_dah_mem = s_squeeze_mem = false;
        }
      }
    }
  }

  // В режиме МАЯКА (при назначенном PIN_MODE_SW) или АПРС внешний ключ заблокирован
  if (s_mode == KM_OFF || keyer_locked_by_beacon_mode()) {  
    if (s_key_down || s_tx_own) tx_release_hot();   // немедленно освобождаем тракт
    if (!keyer_cw_tx_mode() && s_subband_freq != 0) {
      power_subband_off();
      s_subband_freq = 0;
    }
    return;  
  }   
  
  // s_grid_freq — информационная метка; чужой передатчик её обнуляет  
  if (rt.is_transmitting && rt.tx_owner != TX_OWNER_KEY) s_grid_freq = 0;  
  
  if (s_tx_own) wd_report(WD_CH_TX);        // сессия ключа жива — канал TX обслуживаем  

  // Отложенный расчёт сетки VFO (GPOUT/DDS) и прогрев через 10 с после остановки валкодера
  if (s_prep_due_ms != 0 && (int32_t)(now - s_prep_due_ms) >= 0) {
    s_prep_due_ms = 0;
    uint32_t f = keyer_get_freq_hz();
    if (f && s_grid_freq != f && !s_key_down && !rt.is_transmitting) {
      if (vfo_active_backend() == VFO_BACKEND_SI5351) power_set_si(true);
      if (vfo_prepare_grid((uint64_t)f * 1000ULL, 0, 1, true)) {
        vfo_key(false);   // не допускаем выход несущей в эфир после прогрева сетки!
        s_grid_freq = f;
        Serial.printf("[KEY] сетка %lu Hz рассчитана и прогрета\n", (unsigned long)f);
      }
    }
  }
  
  // потенциометр скорости (ADC 26..28): применяется только при повороте ручки
  // (гистерезис ~45 отсчётов ADC = ~1%), чтобы не затирать скорость, заданную в меню
  if (hw_cfg.pin_key_speed >= 26) {  
    static uint32_t adc_next = 0;  
    static int      prev_adc = -1;
    if ((int32_t)(now - adc_next) >= 0) {  
      adc_next = now + 100;  
      int raw_adc = analogRead(hw_cfg.pin_key_speed);
      if (prev_adc < 0 || abs(raw_adc - prev_adc) >= 45) {
        prev_adc = raw_adc;
        uint8_t wmin = constrain(hw_cfg.key_wpm_min, 5, 60);
        uint8_t wmax = constrain(hw_cfg.key_wpm_max, wmin, 60);
        uint8_t w = wmin + (uint32_t)raw_adc * (wmax - wmin) / 4095u;  
        if (w != s_wpm) s_wpm = w;  
      }
    }  
  }  
  
  // забор уровней из ISR: фронт засчитывается, когда новый уровень  
  // стабилен >= 3 мс. Дребезг просто сдвигает момент принятия,  
  // конечное состояние не теряется никогда.  
  bool dit_edge = false, dah_edge = false;  
  bool dit_raw, dah_raw; uint32_t dit_t, dah_t;  
  noInterrupts();  
  dit_raw = s_dit_isr_raw; dit_t = s_dit_isr_t;  
  dah_raw = s_dah_isr_raw; dah_t = s_dah_isr_t;  
  interrupts();  
  if (s_dit_pin < 0) dit_raw = false;         // педаль отключена в конфиге  
  if (s_dah_pin < 0) dah_raw = false;  
  if (dit_raw != s_dit_lvl && (uint32_t)(now - dit_t) >= 3) {  
    s_dit_lvl = dit_raw; dit_edge = true;  
  }  
  if (dah_raw != s_dah_lvl && (uint32_t)(now - dah_t) >= 3) {  
    s_dah_lvl = dah_raw; dah_edge = true;  
  }  
  
  // plain/ultimatic: запоминаем последнюю нажатую  
  if (dit_edge && s_dit_lvl) s_last_paddle_dash = false;  
  if (dah_edge && s_dah_lvl) s_last_paddle_dash = true;  
  
  // element memory: фронт педали внутри чужого элемента/паузы  
  if (s_st == KS_ELEMENT || s_st == KS_SPACE) {  
    if (dit_edge && s_dit_lvl) s_dit_mem = true;  
    if (dah_edge && s_dah_lvl) s_dah_mem = true;  
    if (s_mode == KM_IAMBIC_B && s_dit_lvl && s_dah_lvl) s_squeeze_mem = true;  
  }  
  
  // сторож: непрерывное нажатие > KEY_WD_S  
  if (s_dit_lvl || s_dah_lvl) {  
    if (!s_down_since) s_down_since = now;  
    if (!s_wd_latch && hw_cfg.key_wd_s > 0 &&  
        now - s_down_since > (uint32_t)hw_cfg.key_wd_s * 1000UL) {  
      s_wd_latch = true;  
      diag_event(EV_TX_ABORT, TX_STOP_KEY);   // маркер в журнал  
      tx_release_hot();  
      Serial.println(F("[KEY] watchdog — key-up"));  
    }  
  } else { s_down_since = 0; s_wd_latch = false; }  
  if (s_wd_latch) return;                     // до отпускания обеих педалей  
  
  if (s_tx_end_req) { s_tx_end_req = false; tx_end(); }   // отложенный конец сессии из IRQ  
  
  // --- straight / bug-тире: прямое следование за педалью --------------------  
  if (s_mode == KM_STRAIGHT || s_mode == KM_BUG) {  
    bool straight_pin = (s_mode == KM_STRAIGHT) ? s_dit_lvl : s_dah_lvl;  
    if (straight_pin) {  
      if (!s_tx_own || s_grid_freq != keyer_get_freq_hz()) tx_begin();  
      // bug: поднимаем ключ в IDLE и в паузе между точками — тире не рвётся  
      if (s_tx_own && (s_mode == KM_STRAIGHT || s_st == KS_IDLE || s_st == KS_SPACE))  
        key_hw(true);  
      if (s_mode == KM_STRAIGHT) return;  
    } else if (s_mode == KM_STRAIGHT) {  
      if (s_tx_own) { key_hw(false); tx_end(); }  
      return;  
    } else if (s_key_down && !s_dit_lvl && s_st != KS_ELEMENT) {  
      key_hw(false);                          // bug: тире отпущено, автомат не играет  
    }  
  }  
  
  // --- автоматические режимы -------------------------------------------------  
  switch (s_st) {  
    case KS_IDLE:  
      if (s_dit_lvl || s_dah_lvl || s_dit_mem || s_dah_mem) {  
        tx_begin();  
        if (s_st == KS_ACQUIRE) break;        // ждём release тракта  
        if (!s_tx_own) break;  
        uint8_t el = next_element();  
        if (!el) break;  
        s_dash = (el == 2);  
        key_hw(true);  
        s_phase_end = now + elem_ms(s_dash);  
        s_st = KS_ELEMENT;  
      } else if (s_tx_own && s_tail_until_ms != 0 && (int32_t)(now - s_tail_until_ms) >= 0) {  
        tx_release_hot();                     // время горячего удержания истекло — отпустить тракт
      }  
      break;  
  
    case KS_ACQUIRE:    
      if (!rt.is_transmitting) {              // расписание отпустило    
        s_st = KS_IDLE;                       // повторный захват на след. шаге    
      } else if (now - s_down_since > 2000) { // тракт не освободился за 2 с    
        s_st = KS_IDLE;                       // отдаём попытку, педаль ещё жмётся    
      }                                       // — KS_IDLE перезапустит tx_begin    
      break;    
  
    case KS_ELEMENT:  
    case KS_SPACE:  
      break;                                  // фронты ставит IRQ-таймер  
  
    default: s_st = KS_IDLE; break;  
  }  
}

