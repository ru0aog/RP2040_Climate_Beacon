#pragma once
// ============================================================================
// src/vfo/vfo_pdds.h — DDS-тонгенератор на PIO SM с автотюном pll_sys (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Спецификация:
//  - Топология PIO: периферийные такты закреплены за pll_usb 48 МГц, а pll_sys
//    динамически перестраивается матричным солвером под целевую частоту
//    по метрике подавления дробных спуров;
//  - Генерация меандра на любом свободном GPIO через PIO State Machine с
//    дробным делителем 16.8 и фазово-непрерывной сменой тонов (FSK);
//  - Двухрежимный дизер на Core 1 в SRAM: 24-битный TPDF для телеграфа и
//    25-битный TPDF / MASH-1-1 + RPDF для цифровых мод и узкополосных сеток;
//  - Поддержка привязки к чистым целочисленным узлам без дизера для однотоновых
//    передач и безопасная парковка Core 1 при смене параметров PLL.
//
// Зависимости (для экспорта в сторонние проекты):
//   - Файлы: src/vfo/vfo_iface.h, src/vfo/vfo_dds.h, src/trx/core_sync.h,
//            src/storage/config_parser.h, src/watchdog.h
//            (<hardware/pio.h>, <hardware/clocks.h>, <hardware/pll.h>, <hardware/vreg.h>)
//   - Аппаратура/шины: блок PIO0, системный PLL и регулятор напряжения ядра RP2040
//
// Порядок использования (API):
//   1. vfo_pdds_enter() — настройка тактовой топологии в setup() до старта USB;
//   2. vfo_pdds_init() — поиск оптимальной раскладки pll_sys, инициализация
//      PIO SM и построение таблицы тонов перед сеансом передачи;
//   3. vfo_pdds_operation_set() / vfo_pdds_set_tone_instant() — манипуляция
//      выходом и мгновенное переключение частот тонов;
//   4. vfo_pdds_poll() — непрерывное выполнение контура дизера в loop1() Core 1;
//   5. vfo_pdds_release() / vfo_pdds_clk_boost_exit() — остановка генерации и
//      возврат системной частоты на номинал после передачи.
// ============================================================================

#pragma once  
#include <stdint.h>  
#include <stdbool.h>  
#include <Arduino.h>  
#include "vfo_iface.h"  
  
/* ------------------------- Лимиты частотного плана ------------------------ */  
#define PDDS_CLK_SYS_NOMINAL_HZ  133000000ULL  // базовый режим  
#define PDDS_CLK_SYS_MIN_HZ       48000000ULL  // нижняя граница поиска  
#define PDDS_CLK_SYS_MAX_HZ      390000000ULL  // АБСОЛЮТНЫЙ барьер clk_sys  
#define PDDS_PLL_VCO_MAX_HZ     4300000000ULL  // АБСОЛЮТНЫЙ барьер VCO pll_sys  
#define PDDS_PLL_VCO_MIN_HZ      750000000ULL  // даташит: VCO 750..1600 МГц  
  
#define PDDS_SIMPLE_FRAC_INT_MAX  56u  // вето простых дробей при int<=56  
  
/* ------------------------------ Конфигурация PLL -------------------------- */  
struct PddsPllConfig {  
    uint32_t fbdiv;         // 16..320  
    uint32_t p1;            // 1..7 (p1 >= p2)  
    uint32_t p2;            // 1..7  
    uint64_t clk_sys_hz;    // фактическая системная частота раскладки  
    uint32_t vsel;          // VREG_VOLTAGE_x_xx под частоту  
    bool     is_oc;         // раскладка выше номинала  
    uint32_t refdiv;        // 1..63  
};  
  
extern PddsPllConfig pdds_pll_nominal;  
extern volatile bool pdds_clk_boosted;  
  
/* ------------------------------ Таблица тонов ----------------------------- */  
struct PddsToneParams {  
    uint32_t pio_int;         // целая часть делителя PIO clkdiv (16.8)  
    uint32_t pio_frac;        // дробная часть (8 бит)  
    uint32_t dds_step;        // шаг MASH-1-1, 32 бит; 0 = без дизера  
    uint32_t target_freq_chz; // целевая частота тона, сантгерцы  
};  
  
#define PDDS_TONES_COUNT    180  
#define PDDS_TONE_NONE      255  
  
extern PddsToneParams __attribute__((section(".time_critical.pdds_tones")))  
    pdds_tones[PDDS_TONES_COUNT];  
  
/* --------------------------------- API ------------------------------------ */  
  
/* Топология: clk_peri -> pll_usb 48 МГц (постоянно, чтобы автотюн pll_sys  
   не таскал APB-периферию). clk_usb/adc/rtc на pll_usb уже по дефолту.  
   Вызывать из setup() ДО TinyUSBDevice — вместо vfo_dds_enter(). */  
bool vfo_pdds_enter(void);
  
/* Сухой поиск оптимальной раскладки pll_sys. max_clk_limit=0 — авто.  
   allow_clean_snap: если в сетке pll есть чистый узел (frac=0, dds_step=0)  
   в пределах ±PDDS_CLEAN_SNAP_HZ от цели — выбрать его безусловно.  
   Только для однотоновых мод (CW): snap сдвигает clk_sys и ломает  
   разнос FSK для многотоновых сеток (RTTY/JTTY). */  
PddsPllConfig vfo_pdds_find_optimal_pll(unsigned long target_freq_hz,  
                                        unsigned long long max_clk_limit,  
                                        bool allow_clean_snap);  
  
/* Инициализация: автотюн pll_sys + PIO SM на hw_cfg.pin_freq_out + сетка.  
   allow_clean_snap — см. выше; передавать (ntones == 1). */  
bool vfo_pdds_init(unsigned long base_freq_hz, double step_hz,  
                   bool allow_clean_snap);
  
/* Фазово-непрерывная смена тона (FSK). */  
void vfo_pdds_set_tone_instant(uint8_t tone_index);  
  
/* Ключевание: true — меандр на пине, false — пин в input. */  
void vfo_pdds_operation_set(bool key_down);  
  
/* Узкополосный режим: FRAC-дизер выключен (MFSK/RTTY). */  
void vfo_pdds_set_narrowband(bool on);  
  
/* Boost: разгон под частоту / возврат на номинал 133 МГц. */  
void vfo_pdds_clk_boost_enter(uint32_t target_freq_hz);  
void vfo_pdds_clk_boost_exit(void);  
  
/* Тело дизера — из loop1() на Core 1 каждый цикл. */  
void vfo_pdds_poll(void);  
  
/* Полный сброс MASH-накопителей — только при init/перестройке. */  
void vfo_pdds_dither_reset(void);  
  
/* Release: SM off + running=false, разгон сохраняется (аналог vfo_dds_release). */  
void vfo_pdds_release(void);  
  
/* Диагностика */  
bool     vfo_pdds_running(void);  
bool     vfo_pdds_inited(void);  
extern uint64_t      pdds_current_clk_sys_hz;  
extern volatile bool pdds_cw_mode;
  
/* VfoEngine-обёртка для vfo.cpp */  
const VfoEngine* vfo_engine_pdds(void);

// Сканер чистых узлов (команда PDDSNODES), реализация в vfo_pdds_nodes.cpp  
void vfo_pdds_scan_nodes(uint32_t f_start_hz, uint32_t f_end_hz);

