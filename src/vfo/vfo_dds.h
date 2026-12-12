/**  
 * ============================================================================  
 *  vfo_dds.h — DDS-тонгенератор на PLL_SYS + PIO SM clkdiv (порт vfo_hardware)  
 *  
 *  Архитектура (по референсу RP2040_beacon/vfo_hardware.cpp):  
 *   - ВЧ-тракт: XOSC -> pll_sys (автотюн clk_sys под целевую частоту) ->  
 *     PIO SM clkdiv (делитель 16.8) -> ногодёрг в PIO-программе -> GPIO.  
 *   - Автотюн: vfo_dds_find_optimal_pll() перебирает раскладки pll_sys    
 *     и выбирает clk_sys, при котором делитель PIO ближе всего к целому    
 *     (метрика чистоты спектра). clk_usb уже сидит на pll_usb    
 *     (пересажен в vfo_1tone_enter), поэтому перебор pll_sys    
 *     USB не роняет — отдельная пересадка не нужна.    
 *   - Сетка тонов: f(tone) = base_hz + tone*step_hz; каждый тон — своя  
 *     пара (pio_int, pio_frac) + 32-битный dds_step при фиксированном clk_sys.  
 *   - Дизер на Core 1: MASH-1-1 2-го порядка по дробной части clkdiv  
 *     (коррекция -1..+2 LSB фракции, 32-битное разрешение) + TPDF/RPDF-  
 *     рандомизация — спуры уходят в ВЧ-шум.  
 *   - Узкополосный режим (vfo_dds_set_narrowband): FRAC-дизер выключен —  
 *     чистые дискретные тоны для MFSK/RTTY.  
 *   - Фаза непрерывна: смена тона — атомарная запись clkdiv, накопители  
 *     MASH не сбрасываются.  
 *   - vfo_dds_poll(): тело дизера, вызывать из loop1() на Core 1 каждый цикл.  
 *  
 *  Отличия от vfo_1tone (clk_gpout):  
 *   - разрешение сетки — доли Гц (фазовый аккумулятор), а не узлы div_q8;  
 *   - потолок ~ clk_sys/2 (PIO ногодёрг), зато честный FSK для RTTY/JTTY.  
 *  
 *  Команды: DDSNEAR-аналог, DDSOFF (см. serial_cmd.cpp).  
 * ============================================================================  
 */  
#pragma once  
#include <stdint.h>  
#include <stdbool.h>  
#include <Arduino.h>  
  
/* ------------------------- Лимиты частотного плана ------------------------ */  
// Электрический номинал без вольтмода и абсолютные аппаратные барьеры —  
// как в референсе. Рабочий потолок поиска — vfo_dds_max_clk_sys_hz  
// (min(дефайн, flash-паспорт), если паспортирование появится).  
#define DDS_CLK_SYS_NOMINAL_HZ  133000000ULL  // базовый гражданский режим  
#define DDS_CLK_SYS_MIN_HZ       48000000ULL  // нижняя граница поиска оптимума  
#define DDS_CLK_SYS_MAX_HZ      420000000ULL  // АБСОЛЮТНЫЙ аппаратный барьер clk_sys  
#define DDS_PLL_VCO_MAX_HZ     4300000000ULL  // АБСОЛЮТНЫЙ барьер VCO pll_sys  
#define DDS_FLASH_SCK_MAX_HZ     50000000ULL  // потолок clk_peri для flash SCK  
#define DDS_PLL_VCO_MIN_HZ      750000000ULL  // даташит: VCO 750..1600 МГц
  
#define DDS_SIMPLE_FRAC_INT_MAX  56u  // вето простых дробей при int<=56 (как в референсе)  
  
/* ------------------------------ Конфигурация PLL -------------------------- */  
// Раскладка pll_sys (как в референсе): fbdiv/postdiv + вычисленный clk_sys.  
struct PllConfig {    
    uint32_t fbdiv;         // 16..320    
    uint32_t p1;            // 1..7 (требуется p1 >= p2 — assert SDK)    
    uint32_t p2;            // 1..7    
    uint64_t clk_sys_hz;    // фактическая системная частота раскладки    
    uint32_t vsel;          // VREG_VOLTAGE_x_xx под частоту    
    bool     is_oc;         // раскладка выше номинала (разгон)    
    uint32_t refdiv;        // 1..63    
};    
    
// Профили тактирования (как в референсе):    
extern PllConfig dds_pll_nominal;       // базовый режим (133 МГц)    
extern PllConfig dds_pll_overclock;     // boost-профиль текущего сеанса TX    
extern volatile bool dds_clk_boosted;   // ядро сейчас на boost-раскладке    
  
/* ------------------------------ Таблица тонов ----------------------------- */  
// Тюнинг-слово одного тона сетки (как VfoParameters в референсе).  
struct VfoParameters {    
    uint32_t pio_int;         // целая часть делителя PIO clkdiv (16.8)    
    uint32_t pio_frac;        // дробная часть (8 бит)    
    uint32_t dds_step;        // шаг MASH-1-1, 32 бит; 0 = без дизера    
    uint32_t target_freq_chz; // целевая частота тона, сантгерцы (диагностика)    
};    
    
#define DDS_TONES_COUNT     64    // максимум тонов в сетке    
#define DDS_TONE_NONE      255    
    
// Таблица в RAM-банке горячего кода — читается из poll на Core 1.    
extern VfoParameters __attribute__((section(".time_critical.vfo_tones")))    
    dds_tones[DDS_TONES_COUNT];    
  
extern int dds_pin_freq_out;              // выходной GPIO (задаётся при init)  
#define DDS_OUTPUT_PIN    (dds_pin_freq_out)  
  
/* ------------------------------ Калибровка XOSC --------------------------- */  
// Единая точка калибровки проекта — объявлена в vfo_1tone.h,  
// используется и здесь: все расчёты автотюна идут от неё.  
double calibrated_xosc_hz(void);  
  
/* --------------------------------- API ------------------------------------ */  
  
/* Сухой поиск оптимальной раскладки pll_sys под целевую частоту.  
   max_clk_limit = 0 — авто (эффективный потолок). ВЧ не включается. */  
PllConfig vfo_dds_find_optimal_pll(uint32_t target_frequency_hz,    
                                   uint64_t max_clk_limit = 0);    
  
/* Инициализация генератора: автотюн pll_sys под base_freq_hz, построение  
   таблицы тонов dds_tones[] с шагом step_hz, запуск PIO SM на DDS_OUTPUT_PIN.  
   Вызывать при входе в TX (аналог vfo_hardware_init из референса). */  
void vfo_dds_init(uint32_t base_freq_hz, double step_hz);  
  
/* Мгновенная смена тона: атомарная запись pio_int/pio_frac/dds_step,  
   фаза непрерывна, накопители MASH не сбрасываются. */  
void vfo_dds_set_tone_instant(uint8_t tone_index);  
  
/* Ключевание: key_down=true — несущая/тоны на пине, false — тишина  
   (SM продолжает крутиться, выход в Z/низком уровне). */  
void vfo_dds_operation_set(bool key_down);  
  
/* Узкополосный режим: on=true — FRAC-дизер принудительно выключен  
   (чистые дискретные тоны для MFSK/RTTY вместо шумовой полки). */  
void vfo_dds_set_narrowband(bool on);  
extern volatile uint8_t dds_narrowband_mode;   // 1 = дизер выключен  
  
/* Вход/выход boost-режима clk_sys на время передачи.    
   enter: автотюн pll_sys под target_freq_hz (clk_usb уже на pll_usb —    
          пересадка не требуется), vsel под частоту.    
   exit:  pll_sys -> номинал 133 МГц, vsel -> дефолт. Идемпотентен. */    
void vfo_dds_clk_boost_enter(uint32_t target_freq_hz);  
void vfo_dds_clk_boost_exit(void);  
  
/* Тело дизера MASH-1-1 — вызывать из loop1() на Core 1 каждый цикл. */  
void vfo_dds_poll(void);  
  
/* Полный сброс MASH-накопителей — только при init/перестройке PLL. */  
void vfo_dds_dither_reset(void);  
  
/* Диагностика */  
bool     vfo_dds_running(void);    // генерация активна (key_down)  
bool     vfo_dds_inited(void);     // модуль инициализирован  
uint32_t vfo_dds_current_freq_hz(void);  // текущая рабочая частота, Гц
extern uint64_t dds_current_clk_sys_hz;  // фактический clk_sys (обновляется в set_clk_sys)
