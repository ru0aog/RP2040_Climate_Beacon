/**  
 * ============================================================================  
 *  vfo_vhf.h — УКВ-генератор несущей для RP2040 (30..150 МГц, CW)  
 *  Клон tonegen: та же PIO-DDS машинерия (SM toggle, делитель int+frac8,  
 *  dds_step, boost clk_sys), но с правилами УКВ:  
 *  
 *   - pio_int = 1 РАЗРЕШЁН: f_out = clk_sys/2, потолок = clk_sys_max/2  
 *     (при clk_sys 292 МГц → 146 МГц — 2-метровый диапазон);  
 *   - приоритет «чистых узлов»: frac=0 && dds_step=0 — несущая без дизера,  
 *     без спуров; дизер при pio_int=1 бессмысленен (frac-LSB = clk/512);  
 *   - диапазон 30..150 МГц; любительские: 10 м (28.x), 6 м (50.x), 2 м (144-146);  
 *   - ключевание CW через vfo_vhf_key() — пин output/Z.  
 *  
 *  Ограничение: JTTY-сетка на 2 м невозможна (frac-дизер при int=1 даёт  
 *  спуры -20 dBc). Модуль — для CW/несущей.  
 * ============================================================================  
 */  
#pragma once    
#include <stdint.h>    
#include <stdbool.h>    
#include <Arduino.h>    
    
/* Диапазон модуля, Гц */    
#define VHF_FREQ_MIN_HZ   30000000UL    
#define VHF_FREQ_MAX_HZ  150000000UL    
    
/* Лимиты тактирования (клон TG_*, но со своими именами) */    
#define vhf_CLK_SYS_NOMINAL_HZ  133000000ULL    
#define vhf_CLK_SYS_MIN_HZ       48000000ULL    
#define vhf_CLK_SYS_MAX_HZ      420000000ULL   // абсолютный барьер    
#define vhf_PLL_MAX_HZ         4300000000ULL   // барьер VCO    
#define vhf_XOSC_DEFAULT_PPB             0     // коррекция XOSC, ppb    
    
   
#define vhf_TONE_NONE        0xFF    
#define vfo_vhf_MAX_TONES    1     // CW — одна несущая    
#define vhf_SIMPLE_FRAC_INT_MAX  4 // при int<=4 frac-дизер бессмысленен    

/* Конфигурация PLL (клон TgPllConfig) */    
struct VhfPllConfig {        
    uint32_t fbdiv;        
    uint32_t p1;        
    uint32_t p2;        
    uint32_t refdiv;  
    uint64_t clk_sys_hz;        
    uint32_t vsel;        
    uint32_t is_oc;        
    uint32_t metric;        
    uint32_t clk_sys_div_q8;  // делитель CLK_SYS в 24.8; 256 = 1.0 (выкл)  
};        
    
/* Параметры тона (клон TgToneParams) */    
struct VhfToneParams {      
    uint32_t pio_int;      
    uint32_t pio_frac;      
    uint32_t dds_step;      
    uint32_t target_freq_chz;  // целевая частота, 0.01 Гц (диагностика)      
    double   actual_hz;      
    int32_t  err_mhz;      
};      
    
/* Результат расчёта частотного плана */    
struct VhfPlan {  
    VhfPllConfig  pll;  
    VhfToneParams tone;  
    uint32_t snap_hz;    // ближайшая достижимая частота (без дизера), Гц  
    int32_t  err_mhz;    // ошибка в мГц (snap_hz - f_target)  
    bool     clean;      // frac=0 && step=0 — чистый узел  
    bool     valid;  
};  
    
/* Калиброванная частота XOSC с учётом ppb-коррекции */        
uint64_t vhf_calibrated_xosc_hz(void);        
  
/* Эффективный лимит clk_sys: минимум из vhf_max_clk_sys_hz и аппаратного барьера */  
uint64_t vhf_effective_clk_max(void);  
    
VhfPlan vfo_vhf_calc(uint32_t freq_hz);      
VhfPlan vfo_vhf_find_nearest(uint32_t freq_hz, uint64_t max_clk_limit); // исчерпывающий поиск ближайшей частоты (144-146 МГц), сухой расчёт  
bool    vfo_vhf_tune(uint8_t pin, uint32_t freq_hz);      
bool    vfo_vhf_tune_raw(uint8_t pin, const VhfPllConfig* pll, const VhfToneParams* tone); // применить готовую раскладку без пересчёта  
void    vfo_vhf_key(bool on);      
void    vfo_vhf_off(void);      
double  vfo_vhf_carrier_hz(void);   // фактическая частота несущей      
bool    vfo_vhf_running(void);      
void    vhf_poll(void);             // заглушка — дизер не используется
