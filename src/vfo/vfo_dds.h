/**  
 * ============================================================================  
 *  vfo_dds.h — DDS-тонгенератор на PLL_USB + CLOCK_GPOUT (кГц..~200 МГц)  
 *  
 *  Архитектура (разгон ядра только на время передачи):  
 *   - vfo_dds_enter(): pll_sys -> 384 МГц (vsel=1.30 В, BAUDR-fix,  
 *     запрет прерываний); clk_usb -> pll_sys/8 = 48 МГц (USB жив);  
 *     clk_adc -> pll_sys/8 = 48 МГц; clk_rtc -> pll_sys/8192 ~ 46.9 кГц;  
 *     clk_peri -> clk_sys; pll_usb полностью свободен для ВЧ-синтеза.  
 *   - ВЧ-тракт: XOSC -> pll_usb (refdiv*fbdiv) -> postdiv (p1*p2) ->  
 *     clk_gpoutN (делитель 24.8) -> GP21/23/24/25.  
 *   - Сетка тонов: f(tone) = base_hz + tone*step_hz; каждый тон — свой  
 *     div_q8 при фиксированном pll_out (автотюн по pll_usb).  
 *   - Дизер на Core 1 (384 МГц): Σ-Δ переключение clk_gpout.div между  
 *     соседними значениями — дотягивает до ~Гц; спуры отодвинуты на  
 *     десятки МГц от несущей.  
 *   - Фаза непрерывна: смена div применяется на следующем такте выходного  
 *     цикла без сброса делителя.  
 *   - vfo_dds_exit(): gpout off, домены -> pll_usb 48 МГц,  
 *     pll_sys -> 133 МГц, vsel -> дефолт.  
 *  
 *  Измеренные пределы железа (плата RU0AOG):  
 *   - вход делителя GPOUT: 752 МГц работает, 776 — срыв;  
 *   - VCO pll_usb: захват до ~3.84 ГГц;  
 *   - GPIO-пад: меандр до ~200-250 МГц (400 МГц не выдаёт);  
 *   - дробный делитель работает только при целой части >= 2  
 *     (целый div=1 допустим).  
 *  
 *  Команды: DDSINIT, DDSNEAR <f>, DDSRAW <pin> <rd> <fb> <p1> <p2> <div_q8>,  
 *           DDSOFF; сетка тонов — через DDSGRID <pin> <base> <step> <n>.  
 * ============================================================================  
 */  
#pragma once  
#include <stdint.h>  
#include <stdbool.h>  
#include <Arduino.h>  
  
/* ------------------------- Лимиты частотного плана ------------------------ */  
#define DDS_FREQ_MIN_HZ      1000UL        // нижний край — делитель 24.8 до 2^24  
#define DDS_FREQ_MAX_HZ  200000000UL       // практический потолок GPIO-пада  
  
#define DDS_VCO_MIN_HZ   400000000ULL  
#define DDS_VCO_MAX_HZ  3500000000ULL      // запас от измеренных 3.84 ГГц  
#define DDS_PLL_OUT_MAX  750000000ULL      // потолок входа делителя GPOUT  
  
#define DDS_CLEAN_ERR_HZ        10         // чистый узел при |err| <= 10 Гц  
  
/* Профиль разгона на время передачи */  
#define DDS_SYS_OC_HZ    384000000ULL      // clk_sys в режиме передачи  
#define DDS_SYS_OC_FBDIV       96u         // VCO = 12М*96/... см. .cpp  
#define DDS_SYS_OC_P1           3u  
#define DDS_SYS_OC_P2           1u  
#define DDS_SYS_OC_VSEL  VREG_VOLTAGE_1_30  
#define DDS_SYS_NOM_HZ   133000000ULL      // возврат при выходе  
  
/* ------------------------------ Конфигурация PLL -------------------------- */  
/* Раскладка pll_usb + делителя GPOUT (совместима с GpPllConfig) */  
struct DdsPllConfig {  
    uint32_t refdiv;        // 1..63  
    uint32_t fbdiv;         // 16..320  
    uint32_t p1;            // 1..7 (требуется p1 >= p2 — assert SDK)  
    uint32_t p2;            // 1..7  
    uint32_t gpout_div_q8;  // делитель GPOUT 24.8; 256 = 1.0  
};  
  
struct DdsPlan {  
    DdsPllConfig pll;  
    uint32_t f_act_hz;      // фактическая частота, Гц  
    int32_t  err_hz;        // f_act - f_target, Гц  
    bool     clean;         // gpout_div_q8 % 256 == 0  
    bool     valid;  
};  
  
/* ------------------------------ Сетка тонов ------------------------------- */  
#define DDS_MAX_TONES   64  
#define DDS_TONE_NONE  255  
  
struct DdsToneParams {  
    uint32_t div_q8;            // делитель GPOUT для тона (базовое значение)  
    uint32_t div_q8_alt;        // соседнее значение для дизера (div_q8+1)  
    uint32_t dither_num;        // числитель Брезенхэма: доля alt-значения  
    uint32_t dither_den;        // знаменатель (масштаб накопителя)  
    uint32_t target_freq_chz;   // целевая частота, сантимгерцы (диагностика)  
};  
  
/* --------------------------------- API ------------------------------------ */  
  
/* Вход в режим передачи: pll_sys->384 МГц (vsel=1.30 В, BAUDR-fix),  
   домены usb/adc/rtc/peri -> pll_sys, pll_usb свободен.  
   Вызывать один раз перед первым DDSRAW/DDSGRID.  
   Возвращает false при срыве LOCK. */  
bool     vfo_dds_enter(void);  
  
/* Сухой поиск ближайшей раскладки pll_usb+GPOUT (гибрид: чистый узел  
   при err<=DDS_CLEAN_ERR_HZ, иначе лучший дробный). ВЧ не включается. */  
DdsPlan  vfo_dds_find_nearest(uint32_t freq_hz);  
  
/* Применить готовую раскладку: pll_usb + clk_gpout на pin (GP21/23/24/25). */  
bool     vfo_dds_tune_raw(uint8_t pin, const DdsPllConfig* pll);  
  
/* Построить сетку тонов: f(tone)=base_hz+tone*step_hz, tone=0..ntones-1.  
   Автотюн подбирает pll_out под всю сетку; для каждого тона считает  
   div_q8 и параметры дизера. Требует vfo_dds_enter(). */  
bool     vfo_dds_grid(uint8_t pin, uint32_t base_hz, double step_hz,  
                      uint8_t ntones);  
  
/* Выбор тона мгновенно, фазово-непрерывно (атомарная смена div_q8). */  
void     vfo_dds_set_tone(uint8_t tone_index);  
  
/* Ключевание: enable/disable clk_gpout (пин остаётся на функции GPOUT). */  
void     vfo_dds_key(bool on);  
  
/* Полный выход: gpout off, домены -> pll_usb 48 МГц,  
   pll_sys -> 133 МГц, vsel -> дефолт. Идемпотентен. */  
void     vfo_dds_exit(void);  
  
/* Одна итерация дизера — вызывать из loop1() на Core 1 каждый цикл. */  
void     vfo_dds_poll(void);  
  
/* Диагностика */  
double   vfo_dds_carrier_hz(void);  
double   vfo_dds_tone_hz(uint8_t tone_index);  
bool     vfo_dds_running(void);  
bool     vfo_dds_inited(void);
