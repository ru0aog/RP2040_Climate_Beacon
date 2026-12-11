/**  
 * ============================================================================  
 *  vfo_gpout.h — УКВ-несущая через PLL_USB + CLOCK_GPOUT (30..150 МГц, CW)  
 *  
 *  Архитектура (без разгона ядра):  
 *   - pll_sys пересаживается на 144 МГц (fbdiv=96 p1=4 p2=2, VCO=1152 МГц);  
 *   - clk_usb/clk_adc -> pll_sys/3 = 48 МГц (USB живёт независимо от pll_usb);  
 *   - clk_rtc -> pll_sys/3072 = 46875 Гц; clk_peri -> clk_sys;  
 *   - pll_usb свободен: VCO 400..3500 МГц -> postdiv -> clk_gpout0 -> GP21;    
 *     (потолок входа делителя GPOUT измерен: 752 МГц работает, 776 — срыв)    
 *   - делитель GPOUT 24.8: целый — чистый меандр; дробный — точность ~Гц  
 *     с джиттером (для clk_sys дробь запрещена, для GPOUT — допустима).  
 *  
 *  Команды: GPINIT, GPNEAR <f>, GPRAW <rd> <fb> <p1> <p2> <div_q8>, GPOFF.  
 * ============================================================================  
 */  
#pragma once  
#include <stdint.h>  
#include <stdbool.h>  
#include <Arduino.h>  
  
#define GP_FREQ_MIN_HZ   30000000UL  
#define GP_FREQ_MAX_HZ  150000000UL  
  
#define GP_VCO_MIN_HZ   400000000ULL  
#define GP_VCO_MAX_HZ  3500000000ULL  
#define GP_PLL_OUT_MAX  750000000ULL   // потолок входа делителя GPOUT  
  
#define GP_CLEAN_ERR_HZ  10            // чистый узел берём, если err <= 10 Гц  
  
/* Конфигурация PLL_USB + делителя GPOUT */  
struct GpPllConfig {  
    uint32_t refdiv;        // 1..63  
    uint32_t fbdiv;         // 16..320  
    uint32_t p1;            // 1..7  
    uint32_t p2;            // 1..7  
    uint32_t gpout_div_q8;  // делитель GPOUT 24.8; 256 = 1.0  
};  
  
struct GpPlan {  
    GpPllConfig pll;  
    uint32_t f_act_hz;      // фактическая частота, Гц  
    int32_t  err_hz;        // f_act - f_target, Гц  
    bool     clean;         // gpout_div_q8 % 256 == 0  
    bool     valid;  
};  
  
/* Пересадка доменов: pll_sys->144 МГц, usb/adc/rtc/peri на pll_sys.  
   Вызывать один раз перед первым GPRAW. Возвращает false при срыве LOCK. */  
bool    vfo_gp_init(void);  
  
/* Сухой поиск ближайшей раскладки (гибрид: чистый узел при err<=10 Гц,    
   иначе лучший дробный). ВЧ не включается. */    
GpPlan  vfo_gp_find_nearest(uint32_t freq_hz);  
  
/* Применить готовую раскладку: pll_usb + clk_gpout на pin (GP21/23/24/25). */  
bool    vfo_gp_tune_raw(uint8_t pin, const GpPllConfig* pll);  
  
/* Ключевание CW: enable/disable clk_gpout (пин остаётся на функции GPOUT). */  
void    vfo_gp_key(bool on);  
  
/* Полный выход: gpout off, домены обратно на pll_usb 48 МГц, pll_sys->133 МГц. */  
void    vfo_gp_off(void);  
  
double  vfo_gp_carrier_hz(void);  
bool    vfo_gp_running(void);  
bool    vfo_gp_inited(void);
