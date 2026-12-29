#pragma once
// ============================================================================
// src/modes/rsid.h — кодек маркера автоматического распознавания RSID (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Спецификация:
//  - Формирование 15-символьного 16-FSK маркера Reed-Solomon RS(15,3) над
//    полем GF(16) (шаг тонов 10.767 Гц, длительность символа 92.88 мс) для
//    автоматической настройки приёмного ПО на частоту и вид модуляции;
//  - Поддержка первого и второго наборов кодов (с префиксом ESCAPE и паузой
//    10 символов) и инверсии порядка тонов для нижней боковой полосы (LSB).
//
// Зависимости:
//   - Файлы: src/modes/mode_iface.h, src/vfo/vfo.h, src/diagnostics.h,
//            src/beacon_state.h, src/ui/gui_status.h, src/storage/config_parser.h
//   - Аппаратура/шины: косвенно через менеджер VFO
//
// Порядок использования (API):
//   1. rsid_set_freq() / rsid_load_code() — установка рабочей частоты,
//      12-битного идентификатора моды и флага инверсии тонов;
//   2. mode_rsid() — получение контракта кодека для автомата или секвенсора.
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

