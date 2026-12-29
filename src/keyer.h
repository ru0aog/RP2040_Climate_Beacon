#pragma once  
// ============================================================================  
// src/keyer.h — внешний телеграфный ключ (кейер)  
// Режимы KEY_MODE: 0=off 1=iambicA 2=iambicB 3=straight 4=bug  
//                  5=ultimatic 6=plain (non-squeeze, приоритет последней педали)  
// ============================================================================  
  
#include <Arduino.h>  
  
void    keyer_init(void);        // настройка пинов по hw_cfg, вызов из setup()  
void    keyer_poll(void);        // опрос из loop(), внутри шаг 1 мс  
  
void    keyer_set_mode(uint8_t m);   // KEYMODE — runtime-override  
void    keyer_set_wpm(uint8_t wpm);  // KEYWPM 5..60  
uint8_t keyer_mode(void);  
uint8_t keyer_wpm(void);  
  
bool    keyer_paddle(void);      // педаль/ключ нажат (для телеметрии key=)    
bool    keyer_tx(void);          // кейер владеет трактом (key_tx=)    
void    keyer_note_cw_freq(uint32_t hz);  // запомнить частоту CW-задачи    

// Системные режимы работы устройства (МАЯК / ТЛГ / АПРС KISS TNC)
enum SysOpMode : uint8_t {
  SYS_MODE_BEACON = 0, // МАЯК: расписание TX.TXT + телеметрия + консоль
  SYS_MODE_CW     = 1, // ТЛГ:  ручной телеграфный передатчик (расписание остановлено)
  SYS_MODE_APRS   = 2  // АПРС: KISS TNC модем на частоте [APRS_FREQ] (расписание остановлено)
};

// Текущий действующий режим с учётом аппаратного приоритета [PIN_MODE_SW]=LOW -> CW
SysOpMode sysmode_get(void);
bool      sysmode_is_hw_locked(void);
bool      sysmode_set(SysOpMode m);

// Совместимые хелперы для планировщика, дисплея и кейера:
bool      keyer_cw_tx_mode(void);            // true, если активен режим ТЛГ (аппаратно или программно)
bool      keyer_locked_by_beacon_mode(void); // true, если ключ заблокирован режимом МАЯК или АПРС
bool      sysmode_aprs_mode(void);           // true, если активен режим АПРС (KISS TNC)

// Рабочая частота ключа + валкодер: перестройка «на лету»
uint32_t keyer_get_freq_hz(void);
void     keyer_set_freq_hz(uint32_t hz);
uint16_t keyer_tone_hz(void);
void     keyer_set_tone_hz(uint16_t hz);

// Две строки статуса для OLED (128x32) в режиме CW-передатчика
void     keyer_status_lines(char* line0, size_t len0, char* line1, size_t len1);

