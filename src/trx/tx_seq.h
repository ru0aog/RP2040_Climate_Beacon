#pragma once  
// ============================================================================  
// src/trx/tx_seq.h — секвенсор сегментов TX (этап 2 шаблонизатора)  
// Мода MODE_SEQ: шаблон {RSID}{CAR=s}текст{PAUSE=s}{REP=n} → последовательность  
// сегментов внутри одной TX. Под-моды делят окно/дни задачи.  
//  
// Макросы (регистронезависимые, раскрываются ПОСЛЕ tpl_expand):  
//   {RSID}      — RSID-маркер, код по таблице моды задачи (tx_seq.cpp)  
//   {RSID=N}    — RSID-маркер с явным кодом N  
//   {CAR=сек}   — несущая без модуляции, 1..60 с (прогрев УМ)  
//   {PAUSE=сек} — тишина, 1..600 с (vfo_key(false), AMP остаётся HIGH)  
//   {REP=N}     — повтор всей последовательности, всего N прогонов, 1..10  
//  
// Текстовые сегменты кодируются модой задачи (CW/RTTY/JTTY) — передаётся  
// через tx_seq_set_ctx(). RSID пока заглушен (таблица g[] в rsid.cpp не  
// заполнена): сегмент парсится, код разрешается, на передаче пропускается  
// с диагностикой [SEQ] RSID stub.  
// ============================================================================  
#include <Arduino.h>  
#include "../modes/mode_iface.h"  
  
const Mode* mode_seq(void);  

// Контекст для под-мод — ставится из st_tx_prepare до encode():    
// freq_hz задачи, wpm для CW, param задачи (fallback кода RSID),    
// mode_id — мода текстовых сегментов (MODE_CW/MODE_RTTY/MODE_JTTY),    
// rtty_baud_x100/rtty_shift_hz — параметры RTTY из задачи (0 = дефолт).    
void tx_seq_set_ctx(uint32_t freq_hz, uint8_t wpm, uint8_t param, uint8_t mode_id,  
                    uint16_t rtty_baud_x100, int16_t rtty_shift_hz, uint32_t submode = 0);
  
// Есть ли в тексте макросы этапа 2 ({RSID}/{CAR=}/{PAUSE=}/{REP=}).  
// Вызывается из st_tx_prepare ПОСЛЕ tpl_expand — до выбора мода.  
bool tx_seq_present(const char* text);
  
// Геттеры контекста активной задачи — для телеметрии [ST] (gui_status.cpp).    
// Возвращают значения последнего tx_seq_set_ctx(); для ручных *TX-команд    
// ctx ставится в обработчике команды (иначе вернут 0/"?").    
const char* tx_seq_mode_name(void);   // имя моды текстовых сегментов ("CW"/"RTTY"/...)    
uint32_t  tx_seq_freq_hz(void);       // частота задачи, Гц

// Формирование двух строк статуса для OLED (строка 0: TX/OFF + мода 4 симв + частота; строка 1: параметры)
void      tx_seq_status_lines(bool active_tx, char* line0, size_t len0, char* line1, size_t len1);

