/**  
 * ============================================================================  
 *  vfo_gpout.cpp — УКВ-несущая через PLL_USB + CLOCK_GPOUT  
 *  См. архитектуру в vfo_gpout.h. Ядро НЕ разгоняется.  
 * ============================================================================  
 */  
#include "vfo_gpout.h"  
#include "vfo_vhf.h"                 // vhf_calibrated_xosc_hz()  
#include "../led.h"                  // led_set() — маркеры отладки  
  
#include "pico/stdlib.h"  
#include "hardware/clocks.h"  
#include "hardware/pll.h"  
#include "hardware/gpio.h"  
#include "hardware/structs/clocks.h"  
#include "hardware/structs/pll.h"  
#include "hardware/structs/ssi.h"  
#include "hardware/sync.h"  
#include <math.h>  
#include <string.h>  
  
// ----------------------------------------------------------------------------  
// Константы доменов  
// ----------------------------------------------------------------------------  
  
// pll_sys: 12 МГц * 96 / (4*2) = 144 МГц, VCO = 1152 МГц  
#define GP_SYS_FBDIV   96u  
#define GP_SYS_P1      4u  
#define GP_SYS_P2      2u  
#define GP_SYS_HZ      144000000u  
  
// Номинал pll_sys проекта: 12*133/(6*2) = 133 МГц, VCO = 1596 МГц  
#define GP_SYS_NOM_FBDIV  133u  
#define GP_SYS_NOM_P1     6u  
#define GP_SYS_NOM_P2     2u  
#define GP_SYS_NOM_HZ     133000000u  
  
// pll_usb номинал: 12*100/(5*5) = 48 МГц, VCO = 1200 МГц  
#define GP_USB_NOM_FBDIV  100u  
#define GP_USB_NOM_P1     5u  
#define GP_USB_NOM_P2     5u  
  
#define GP_RTC_HZ       46875u         // 144e6/3072 ровно; 48e6/1024 ровно  
  
// ----------------------------------------------------------------------------  
// Состояние  
// ----------------------------------------------------------------------------  
  
static bool     gp_inited   = false;   // домены пересажены на pll_sys=144  
static bool     gp_running  = false;   // несущая активна  
static bool     gp_key_on   = false;  
static uint8_t  gp_pin      = 21;  
static clock_handle_t gp_clk_idx = clk_gpout0;  
static uint32_t gp_pll_out_hz = 0;     // выход pll_usb, Гц  
static uint32_t gp_div_q8     = 256;   // текущий делитель GPOUT  
static double   gp_carrier_hz = 0.0;  
  
// ----------------------------------------------------------------------------  
// Утилиты  
// ----------------------------------------------------------------------------  
  
// clk_gpoutN по номеру пина: GP21->0, GP23->1, GP24->2, GP25->3  
static bool gp_clk_for_pin(uint8_t pin, clock_handle_t* clk_idx) {  
    switch (pin) {  
        case 21: *clk_idx = clk_gpout0; return true;  
        case 23: *clk_idx = clk_gpout1; return true;  
        case 24: *clk_idx = clk_gpout2; return true;  
        case 25: *clk_idx = clk_gpout3; return true;  
        default: return false;  
    }  
}  
  
// Делитель flash под clk_sys (та же логика, что в vfo_vhf)  
static void __not_in_flash_func(gp_set_flash_div)(uint32_t clk_sys_hz) {  
    const uint32_t FLASH_SAFE_MAX_HZ = 48000000u;  
    uint32_t baud = (clk_sys_hz + FLASH_SAFE_MAX_HZ - 1) / FLASH_SAFE_MAX_HZ;  
    baud = (baud + 1u) & ~1u;  
    if (baud < 2u)  baud = 2u;  
    if (baud > 34u) baud = 34u;  
    ssi_hw->ssienr = 0;  
    ssi_hw->baudr  = baud;  
    ssi_hw->ssienr = 1;  
}  
  
// Пересадка clk_sys на XOSC -> pll_init(pll_sys) -> обратно на pll_sys.  
// Вызывается с выключенными прерываниями, код в RAM.  
static bool __not_in_flash_func(gp_set_pll_sys)(uint32_t fbdiv, uint32_t p1,  
                                                uint32_t p2, uint32_t out_hz) {  
    uint32_t xosc = (uint32_t)vhf_calibrated_xosc_hz();  
  
    clock_configure(clk_sys,  
                    CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
                    CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,  
                    xosc, xosc);  
  
    pll_init(pll_sys, 1, xosc * fbdiv, p1, p2);  
  
    uint32_t timeout = 20000;  
    while (!(pll_sys_hw->cs & PLL_CS_LOCK_BITS) && --timeout)  
        tight_loop_contents();  
    if (!timeout) return false;  
  
    gp_set_flash_div(out_hz);  
  
    clock_configure(clk_sys,  
                    CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
                    CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
                    out_hz, out_hz);  
    busy_wait_us(10);  
    return true;  
}  
  
// Перенастройка pll_usb на лету БЕЗ reset блока (clk_usb на pll_sys —  
// USB не умрёт). clk_sys в этот момент на pll_sys — безопасно.  
static bool __not_in_flash_func(gp_set_pll_usb)(const GpPllConfig* cfg,  
                                                uint32_t* out_hz) {  
    uint32_t xosc = (uint32_t)vhf_calibrated_xosc_hz();  
    uint32_t refdiv = (cfg->refdiv == 0) ? 1u : cfg->refdiv;  
  
    // refdiv меняется только через полный сброс — но после boot pll_usb  
    // стоит на refdiv=1; если просят другой — делаем pll_init (USB уже  
    // на pll_sys, порт не умрёт).  
    uint32_t cur_refdiv = (pll_usb_hw->cs & PLL_CS_REFDIV_BITS) >> PLL_CS_REFDIV_LSB;  
    if (refdiv != cur_refdiv) {  
        uint64_t ref_hz = (xosc + refdiv - 1u) / refdiv;  
        pll_init(pll_usb, refdiv, (uint32_t)(ref_hz * cfg->fbdiv),  
                 cfg->p1, cfg->p2);  
    } else {  
        // prim -> fbdiv: сначала делители выхода, потом VCO  
        pll_usb_hw->prim = (cfg->p1 << PLL_PRIM_POSTDIV1_LSB) |  
                           (cfg->p2 << PLL_PRIM_POSTDIV2_LSB);  
        pll_usb_hw->fbdiv_int = cfg->fbdiv;  
    }  
  
    uint32_t timeout = 20000;  
    while (!(pll_usb_hw->cs & PLL_CS_LOCK_BITS) && --timeout)  
        tight_loop_contents();  
    if (!timeout) return false;  
  
    *out_hz = (uint32_t)((uint64_t)xosc * cfg->fbdiv /  
                         ((uint64_t)refdiv * cfg->p1 * cfg->p2));  
    return true;  
}  
  
// ----------------------------------------------------------------------------  
// GPINIT — пересадка доменов на pll_sys=144 МГц  
// ----------------------------------------------------------------------------  
  
bool vfo_gp_init(void) {  
    if (gp_inited) return true;  
    uint32_t xosc = (uint32_t)vhf_calibrated_xosc_hz();  
  
    uint32_t ints = save_and_disable_interrupts();  
    bool ok = gp_set_pll_sys(GP_SYS_FBDIV, GP_SYS_P1, GP_SYS_P2, GP_SYS_HZ);  
    restore_interrupts(ints);  
    if (!ok) return false;  
  
    // clk_usb -> pll_sys/3 = 48 МГц (USB теперь независим от pll_usb)  
    clock_configure(clk_usb, 0,  
                    CLOCKS_CLK_USB_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
                    GP_SYS_HZ, 48000000u);  
    // clk_adc -> pll_sys/3 = 48 МГц  
    clock_configure(clk_adc, 0,  
                    CLOCKS_CLK_ADC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
                    GP_SYS_HZ, 48000000u);  
    // clk_rtc -> pll_sys/3072 = 46875 Гц (делитель целый)  
    clock_configure(clk_rtc, 0,  
                    CLOCKS_CLK_RTC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
                    GP_SYS_HZ, GP_RTC_HZ);  
    // clk_peri -> clk_sys (auxsrc 0 = clk_sys): pll_usb будет перестраиваться  
    clock_configure(clk_peri, 0,  
                    CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
                    GP_SYS_HZ, GP_SYS_HZ);  
  
    gp_inited = true;  
    return true;  
}  
  
// ----------------------------------------------------------------------------  
// GPNEAR — гибридный поиск (ускорённый vfo_vhf_find_nearest)  
// ----------------------------------------------------------------------------  
  
GpPlan vfo_gp_find_nearest(uint32_t freq_hz) {  
    GpPlan best; memset(&best, 0, sizeof(best));  
    GpPlan best_clean; memset(&best_clean, 0, sizeof(best_clean));  
    best.err_hz = INT32_MAX; best_clean.err_hz = INT32_MAX;  
  
    uint64_t xosc = vhf_calibrated_xosc_hz();  
    uint64_t f = freq_hz;  
  
    // Перебор refdiv/postdiv/fbdiv. refdiv — тонкий параметр: шаг VCO    
    // 12 МГц/refdiv, при refdiv>1 сетка pll_out густеет и ошибка падает    
    // до единиц Гц. Диапазон fbdiv сужается аналитически, поэтому    
    // полный перебор не взрывается: итераций ~ как при refdiv=1.    
    for (uint32_t refdiv = 1; refdiv <= 63; refdiv++) {    
      uint64_t ref_hz = (xosc + refdiv - 1) / refdiv;   // округление вверх    
      for (uint32_t p1 = 1; p1 <= 7; p1++) {    
        for (uint32_t p2 = 1; p2 <= 7; p2++) {    
            uint32_t pd = p1 * p2;    
            uint64_t fb_lo = (GP_VCO_MIN_HZ + ref_hz - 1) / ref_hz;    
            uint64_t fb_hi = GP_VCO_MAX_HZ / ref_hz;      
            uint64_t fb_out = (uint64_t)GP_PLL_OUT_MAX * pd / ref_hz + 1;      
            if (fb_out < fb_hi) fb_hi = fb_out;      
            uint64_t fb_need = (f * pd + ref_hz - 1) / ref_hz;  // pll_out >= f    
            if (fb_need > fb_lo) fb_lo = fb_need;    
            if (fb_hi > 320) fb_hi = 320;    
            if (fb_lo < 16) fb_lo = 16;    
            if (fb_lo > fb_hi) continue;    
    
            for (uint32_t fb = (uint32_t)fb_lo; fb <= (uint32_t)fb_hi; fb++) {    
                uint64_t pll_out = ref_hz * fb / pd;    
                if (pll_out > GP_PLL_OUT_MAX) continue;    
  
                // Идеальный делитель 24.8 — БЕЗ округления: floor и ceil    
                // дают два ближайших кандидата, ошибка <= 1 LSB делителя    
                // (~единицы Гц на выходе).    
                uint64_t ideal_fl = (pll_out * 256ULL) / f;    
                uint64_t ideal_ce = ideal_fl + 1;    
    
                // Кандидаты: floor/ceil дробного + floor/ceil чистого узла    
                uint64_t cand[4] = {    
                    ideal_fl,    
                    ideal_ce,    
                    ideal_fl & ~0xFFULL,    
                    (ideal_fl + 0xFFULL) & ~0xFFULL    
                };    
                for (int c = 0; c < 4; c++) {    
                    uint64_t dq8 = cand[c];  
                    if (dq8 < 256 || dq8 > 0xFFFFFFULL) continue;  
                    uint64_t fa = pll_out * 256ULL / dq8;  
                    int64_t err = (int64_t)fa - (int64_t)f;  
                    uint64_t aerr = (err < 0) ? (uint64_t)(-err) : (uint64_t)err;  
                    bool clean = ((dq8 & 0xFFu) == 0);  
  
                    if (aerr < (uint64_t)llabs(best.err_hz)) {  
                        best.pll.refdiv = refdiv; best.pll.fbdiv = fb; 
                        best.pll.p1 = p1; best.pll.p2 = p2;  
                        best.pll.gpout_div_q8 = (uint32_t)dq8;  
                        best.f_act_hz = (uint32_t)fa;  
                        best.err_hz = (int32_t)err;  
                        best.clean = clean; best.valid = true;  
                    }  
                    if (clean && aerr < (uint64_t)llabs(best_clean.err_hz)) {  
                        best_clean.pll.refdiv = refdiv; best_clean.pll.fbdiv = fb;
                        best_clean.pll.p1 = p1; best_clean.pll.p2 = p2;  
                        best_clean.pll.gpout_div_q8 = (uint32_t)dq8;  
                        best_clean.f_act_hz = (uint32_t)fa;  
                        best_clean.err_hz = (int32_t)err;  
                        best_clean.clean = true; best_clean.valid = true;  
                    }  
                    if (err == 0) {                            // точное попадание      
                        if (clean) return best_clean;          // чистое — идеал      
                        return best;                           // дробное, err=0      
                    }      
                }    
            }    
        }    
      }    
    }    
    
    // Гибрид: чистый узел в пределах GP_CLEAN_ERR_HZ — иначе лучший дробный    
    if (best_clean.valid && llabs(best_clean.err_hz) <= GP_CLEAN_ERR_HZ)    
        return best_clean;    
    return best;    
}    
  
// ----------------------------------------------------------------------------  
// GPRAW — применить раскладку  
// ----------------------------------------------------------------------------  
  
bool vfo_gp_tune_raw(uint8_t pin, const GpPllConfig* pll) {  
    if (!pll) return false;  
    if (pll->refdiv < 1 || pll->refdiv > 63) return false;  
    if (pll->fbdiv < 16 || pll->fbdiv > 320) return false;  
    if (pll->p1 < 1 || pll->p1 > 7 || pll->p2 < 1 || pll->p2 > 7) return false;  
    if (pll->gpout_div_q8 < 256u || pll->gpout_div_q8 > 0xFFFFFFu) return false;  
    if (!gp_clk_for_pin(pin, &gp_clk_idx)) return false;  
    if (!gp_inited && !vfo_gp_init()) return false;  
  
    uint32_t out_hz = 0;  
    uint32_t ints = save_and_disable_interrupts();  
    bool ok = gp_set_pll_usb(pll, &out_hz);  
    restore_interrupts(ints);  
    if (!ok) return false;  
  
    gp_pll_out_hz = out_hz;  
    gp_div_q8 = pll->gpout_div_q8;  
    gp_pin = pin;  
    gp_carrier_hz = (double)out_hz * 256.0 / (double)gp_div_q8;  
  
    // clk_gpoutN -> pll_usb, делитель 24.8, enable  
    clock_configure(gp_clk_idx, 0,  
                    CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,  
                    out_hz, (uint32_t)lrint(gp_carrier_hz));  
    clocks_hw->clk[gp_clk_idx].div = gp_div_q8;   // точный делитель поверх SDK  
  
    gpio_set_function(pin, GPIO_FUNC_GPCK);  
    gp_running = true;  
    vfo_gp_key(true);  
    return true;  
}  
  
// Ключевание: enable/disable clk_gpout — пин уходит в Z, без глитчей SRC  
void vfo_gp_key(bool on) {  
    if (!gp_running) return;  
    if (on)  clocks_hw->clk[gp_clk_idx].ctrl |=  CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS;  
    else     clocks_hw->clk[gp_clk_idx].ctrl &= ~CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS;  
    gp_key_on = on;  
}  
  
// ----------------------------------------------------------------------------  
// GPOFF — полный возврат доменов к номиналу  
// ----------------------------------------------------------------------------  
  
void vfo_gp_off(void) {  
    if (gp_running) {  
        vfo_gp_key(false);  
        gpio_set_function(gp_pin, GPIO_FUNC_SIO);  
        gpio_set_dir(gp_pin, GPIO_IN);  
        gp_running = false;  
    }  
    if (!gp_inited) return;  
  
    // pll_usb -> номинал 48 МГц (clk_usb/adc/rtc/peri возвращаем на него)  
    pll_init(pll_usb, 1, 1200000000u, GP_USB_NOM_P1, GP_USB_NOM_P2);  
  
    clock_configure(clk_usb, 0,  
                    CLOCKS_CLK_USB_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,  
                    48000000u, 48000000u);  
    clock_configure(clk_adc, 0,  
                    CLOCKS_CLK_ADC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,  
                    48000000u, 48000000u);  
    clock_configure(clk_rtc, 0,  
                    CLOCKS_CLK_RTC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,  
                    48000000u, GP_RTC_HZ);  
    clock_configure(clk_peri, 0,  
                    CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,  
                    48000000u, 48000000u);  
  
    // pll_sys -> номинал 133 МГц  
    uint32_t ints = save_and_disable_interrupts();  
    gp_set_pll_sys(GP_SYS_NOM_FBDIV, GP_SYS_NOM_P1, GP_SYS_NOM_P2, GP_SYS_NOM_HZ);  
    restore_interrupts(ints);  
  
    gp_inited = false;  
}  
  
double vfo_gp_carrier_hz(void) { return gp_carrier_hz; }  
bool   vfo_gp_running(void)    { return gp_running; }  
bool   vfo_gp_inited(void)     { return gp_inited; }
