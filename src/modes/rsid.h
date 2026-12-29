#pragma once
// ============================================================================
// src/modes/rsid.h — мода RSID: 16-тоновая MFSK-маркер перед посылкой
// ============================================================================

#include "mode_iface.h"

// Коды RSID (по таблице fldigi rsid_defs.cxx)
#define RSID_CW              26
#define RSID_RTTY_ASCII_7    37
#define RSID_RTTY_ASCII_8    38
#define RSID_RTTY_45         39
#define RSID_RTTY_50         40
#define RSID_RTTY_75         41
#define RSID_CONTESTIA_8_250 49
#define RSID_MFSK16          57
#define RSID_OLIVIA_8_250    69
#define RSID_OLIVIA_16_500   70
#define RSID_DOMINOEX_8      86
#define RSID_DOMINOEX_8_FEC  97
#define RSID_FELD_HELL       104
#define RSID_THOR_8          137
#define RSID_THOR_11         143
#define RSID_EOT             263
#define RSID_IFKP            1171
// #define RSID_JTTY         <код> — добавить при наличии в таблице

const Mode* mode_rsid(void);

// Задать рабочую частоту для второго бёрста RSID_LIST2 (в Гц)
void rsid_set_freq(uint32_t freq_hz);

// Загрузка кода RSID (до start()). false — код вне диапазона.
// reverse = false: обычный порядок тонов 0..15 (для USB)
// reverse = true:  инверсия тонов 15..0 (для LSB, как в fldigi cRsId::send)
bool rsid_load_code(uint16_t code, bool reverse = false);

