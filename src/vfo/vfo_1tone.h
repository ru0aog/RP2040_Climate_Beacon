/**  
 * ============================================================================  
 *  vfo_1tone.h — DDS-тонгенератор на PLL_USB + CLOCK_GPOUT (1кГц..225 МГц)  
 *  
 *  Архитектура (разгон ядра только на время передачи):  
 *   - vfo_1tone_enter(): pll_sys -> 384 МГц (vsel=1.30 В, BAUDR-fix,  
 *     запрет прерываний); clk_usb -> pll_sys/8 = 48 МГц (USB жив);  
 *     clk_adc -> pll_sys/8 = 48 МГц; clk_rtc -> pll_sys/8192 ~ 46.9 кГц;  
 *     clk_peri -> clk_sys; pll_usb полностью свободен для ВЧ-синтеза.  
 *   - ВЧ-тракт: XOSC -> pll_usb (refdiv*fbdiv) -> postdiv (p1*p2) ->  
 *     clk_gpoutN (делитель 24.8) -> GP21/23/24/25.  
 *   - Сетка тонов: f(tone) = base_hz + tone*step_hz; каждый тон — свой  
 *     div_q8 при фиксированном pll_out (автотюн по pll_usb).  
 *   - Дизер на Core 1 (192 МГц): MASH-1-1 2-го порядка по дробной части    
 *     clk_gpout.div (±1..2 LSB фракции, 32-битное разрешение) — спуры    
 *     уходят в ВЧ-шум вместо периодических линий Брезенхэма.    
 *   - Фаза непрерывна: смена div применяется на следующем такте выходного  
 *     цикла без сброса делителя.  
 *   - vfo_1tone_exit(): gpout off, домены -> pll_usb 48 МГц,  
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
 *           DDSOFF; сетка тонов — через DDSGRID <base> <step> <n>.    
 * ============================================================================  
 */  
#pragma once  
#include <stdint.h>  
#include <stdbool.h>  
#include <Arduino.h>  

// Калиброванная частота XOSC, Гц. Пока калибровка отключена — возвращает  
// номинал 12 МГц. Единая точка: когда калибровку вернёте, правится только  
// тело функции в vfo_dds.cpp, все вызовы остаются как есть.  
double calibrated_xosc_hz(void);  

/* ------------------------- Лимиты частотного плана ------------------------ */  
#define DDS_FREQ_MIN_HZ      499UL         // нижний край — делитель 24.8 до 2^24  
#define DDS_FREQ_MAX_HZ  255000000UL       // практический потолок GPIO-пада  
  
#define DDS_VCO_MIN_HZ   400000000ULL  
#define DDS_VCO_MAX_HZ  3500000000ULL      // запас от измеренных 3.84 ГГц  
#define DDS_PLL_OUT_MAX  750000000ULL      // потолок входа делителя GPOUT  
  
#define DDS_CLEAN_ERR_HZ        10         // чистый узел при |err| <= 10 Гц  
  
/* Профиль разгона на время передачи */  
#define DDS_SYS_HZ      192000000ULL  
#define DDS_SYS_FBDIV    96u  
#define DDS_SYS_P1        6u  
#define DDS_SYS_P2        1u  
#define DDS_SYS_VSEL    VREG_VOLTAGE_1_15 
#define DDS_SYS_NOM_HZ   133000000ULL      // возврат при выходе  

/* ------------------------------ Конфигурация PLL -------------------------- */  
/* Раскладка pll_usb + делителя GPOUT (совместима с GpPllConfig) */  
struct DdsPllConfig {    
    uint32_t refdiv;        // 1..63    
    uint32_t fbdiv;         // 16..320    
    uint32_t p1;            // 1..7 (требуется p1 >= p2 — assert SDK)    
    uint32_t p2;            // 1..7    
    uint32_t gpout_div_q8;  // делитель GPOUT 24.8; 256 = 1.0      
    uint32_t dither_step;   // шаг MASH-1-1, 32 бит (0..2^32-1); 0 = без дизера      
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
    uint32_t div_q8;        // делитель GPOUT для тона (базовое значение)      
    uint32_t dither_step;   // шаг MASH-1-1, 32 бит (остаток ниже LSB делителя)      
    uint32_t frac;          // дробная часть делителя, 0..255 (диагностика)      
    uint32_t f_act_hz;      // фактическая частота тона, Гц      
};      
  
/* --------------------------------- API ------------------------------------ */  
  
/* Вход в режим передачи: pll_sys->384 МГц (vsel=1.30 В, BAUDR-fix),  
   домены usb/adc/rtc/peri -> pll_sys, pll_usb свободен.  
   Вызывать один раз перед первым DDSRAW/DDSGRID.  
   Возвращает false при срыве LOCK. */  
bool     vfo_1tone_enter(void);  
  
/* Сухой поиск ближайшей раскладки pll_usb+GPOUT (гибрид: чистый узел  
   при err<=DDS_CLEAN_ERR_HZ, иначе лучший дробный). ВЧ не включается. */  
DdsPlan  vfo_1tone_find_nearest(uint32_t freq_hz);  
  
/* Применить готовую раскладку: pll_usb + clk_gpout на pin (GP21/23/24/25). */  
bool     vfo_1tone_tune_raw(uint8_t pin, const DdsPllConfig* pll);  
  
/* Построить сетку тонов: f(tone)=base_hz+tone*step_hz, tone=0..ntones-1.  
   Автотюн подбирает pll_out под всю сетку; для каждого тона считает  
   div_q8 и параметры дизера. Требует vfo_1tone_enter(). */  
bool     vfo_1tone_grid(uint32_t base_hz, double step_hz, uint8_t ntones);    
  
/* Выбор тона мгновенно, фазово-непрерывно (атомарная смена div_q8). */  
void     vfo_1tone_set_tone(uint8_t tone_index);  
  
/* Ключевание: enable/disable clk_gpout (пин остаётся на функции GPOUT). */  
void     vfo_1tone_key(bool on);  
  
/* Полный выход: gpout off, домены -> pll_usb 48 МГц,  
   pll_sys -> 133 МГц, vsel -> дефолт. Идемпотентен. */  
void     vfo_1tone_exit(void);  
  
/* Одна итерация дизера — вызывать из loop1() на Core 1 каждый цикл. */  
void     vfo_1tone_poll(void);  

void vfo_1tone_release(void);   // gpout off + running=false, разгон сохраняется

/* Диагностика */    
double   vfo_1tone_carrier_hz(void);      
bool     vfo_1tone_running(void);    
bool     vfo_1tone_inited(void);  
  
/* Доступ к сетке тонов: параметры тона idx (div_q8, dither_step, f_act_hz).    
   Возвращает false, если сетка не построена или idx вне диапазона.    
   Для вывода реальных частот тонов после RTTYTX/JTTYTX. */    
bool     vfo_1tone_tone_params(uint8_t idx, DdsToneParams* out);    
uint8_t  vfo_1tone_tone_count(void);   // число тонов в активной сетке, 0 если нет

