/**  
 * ============================================================================  
 *  vfo_dds.cpp — DDS-тонгенератор на PLL_USB + CLOCK_GPOUT  
 *  См. архитектуру в vfo_dds.h.  
 *  
 *  Отличия от vfo_gpout:  
 *   - pll_sys разгоняется до 384 МГц на время сеанса (vsel=1.30 В) —  
 *     дизер на Core 1 работает быстрее, спуры отодвинуты дальше;  
 *   - сетка тонов: каждому тону свой div_q8 + параметры дизера;  
 *   - vfo_dds_poll() пишет clk_gpout.div каждую итерацию (Σ-Δ по Брезенхэму);  
 *   - фаза непрерывна: смена div применяется на следующем такте без сброса.  
 * ============================================================================  
 */  
#include "vfo_dds.h"  
#include "vfo_vhf.h"                 // vhf_calibrated_xosc_hz()  
#include "../led.h"                  // led_set() — маркеры отладки  
#include "../trx/core_sync.h"        // core_sync_park_core1/unpark_core1 

#include "pico/stdlib.h"  
#include "hardware/clocks.h"  
#include "hardware/pll.h"  
#include "hardware/gpio.h"  
#include "hardware/vreg.h"  
#include "hardware/structs/clocks.h"  
#include "hardware/structs/pll.h"  
#include "hardware/structs/ssi.h"  
#include "hardware/sync.h"  
#include <math.h>  
#include <string.h>  
  
// ----------------------------------------------------------------------------  
// Константы доменов  
// ----------------------------------------------------------------------------  
  
// pll_sys рабочий (TX): 12 МГц * 96 / (3*1) = 384 МГц, VCO = 1152 МГц  
#define DDS_SYS_FBDIV   96u  
#define DDS_SYS_P1      3u  
#define DDS_SYS_P2      1u  
#define DDS_SYS_HZ      384000000u  
#define DDS_SYS_VSEL    VREG_VOLTAGE_1_30  
  
// pll_sys номинал проекта: 12*133/(6*2) = 133 МГц, VCO = 1596 МГц  
#define DDS_SYS_NOM_FBDIV  133u  
#define DDS_SYS_NOM_P1     6u  
#define DDS_SYS_NOM_P2     2u  
  
// pll_usb номинал: 12*100/(5*5) = 48 МГц, VCO = 1200 МГц  
#define DDS_USB_NOM_FBDIV  100u  
#define DDS_USB_NOM_P1     5u  
#define DDS_USB_NOM_P2     5u  
  
// Домены при clk_sys=384 МГц  
#define DDS_USB_HZ      48000000u    // 384/8  
#define DDS_ADC_HZ      48000000u    // 384/8  
#define DDS_RTC_HZ      46875u       // 384e6/8192 = 46875 ровно  
  
// ----------------------------------------------------------------------------  
// Состояние  
// ----------------------------------------------------------------------------  
  
static bool     dds_inited   = false;  // домены пересажены, ядро на 384 МГц  
static bool     dds_running  = false;  // несущая активна  
static bool     dds_key_on   = false;  
static uint8_t  dds_pin      = 21;  
static clock_handle_t dds_clk_idx = clk_gpout0;  
static uint32_t dds_pll_out_hz = 0;    // выход pll_usb, Гц  
static double   dds_carrier_hz = 0.0;  
  
// Сетка тонов  
static DdsToneParams dds_tones[DDS_MAX_TONES];  
static uint8_t  dds_ntones   = 0;  
static uint32_t dds_base_hz  = 0;  
static double   dds_step_hz  = 0.0;  
  
// Атомарный снимок активного тона (Core0 пишет, Core1 читает)  
static volatile uint32_t dds_target_div_q8 = 256;  
static volatile uint32_t dds_target_step   = 0;    // шаг Брезенхэма (0..255)  
static volatile uint32_t dds_target_frac   = 0;    // базовая frac-часть  
static volatile bool     dds_tone_changed  = false;  
static volatile bool     dds_dither_reset  = false;  
  
// ----------------------------------------------------------------------------  
// Утилиты  
// ----------------------------------------------------------------------------  
  
// clk_gpoutN по номеру пина: GP21->0, GP23->1, GP24->2, GP25->3  
static bool dds_clk_for_pin(uint8_t pin, clock_handle_t* clk_idx) {  
    switch (pin) {  
        case 21: *clk_idx = clk_gpout0; return true;  
        case 23: *clk_idx = clk_gpout1; return true;  
        case 24: *clk_idx = clk_gpout2; return true;  
        case 25: *clk_idx = clk_gpout3; return true;  
        default: return false;  
    }  
}  
  
// Делитель flash под clk_sys (та же логика, что в vfo_gpout/vfo_vhf)  
static void __not_in_flash_func(dds_set_flash_div)(uint32_t clk_sys_hz) {  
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
static bool __not_in_flash_func(dds_set_pll_sys)(uint32_t fbdiv, uint32_t p1,  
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
  
    dds_set_flash_div(out_hz);  
  
    clock_configure(clk_sys,  
                    CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
                    CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
                    out_hz, out_hz);  
    busy_wait_us(10);  
    return true;  
}  
  
// Перенастройка pll_usb ПРЯМОЙ записью регистров (НЕ pll_init):  
// pll_init пересчитывает fbdiv с округлением (±1) и содержит assert p1>=p2.  
// clk_usb на pll_sys — USB не умрёт при сбросе pll_usb.  
static bool __not_in_flash_func(dds_set_pll_usb)(const DdsPllConfig* cfg,  
                                                 uint32_t* out_hz) {  
    uint32_t xosc = (uint32_t)vhf_calibrated_xosc_hz();  
    uint32_t refdiv = (cfg->refdiv == 0) ? 1u : cfg->refdiv;  
  
    uint32_t ints = save_and_disable_interrupts();  
  
    // Полный сброс PLL: power down всё  
    pll_usb_hw->pwr = PLL_PWR_PD_BITS | PLL_PWR_VCOPD_BITS |  
                      PLL_PWR_POSTDIVPD_BITS | PLL_PWR_DSMPD_BITS;  
    pll_usb_hw->fbdiv_int = cfg->fbdiv;  
    pll_usb_hw->cs = (pll_usb_hw->cs & ~PLL_CS_REFDIV_BITS) |  
                     (refdiv << PLL_CS_REFDIV_LSB);  
    pll_usb_hw->prim = (cfg->p1 << PLL_PRIM_POSTDIV1_LSB) |  
                       (cfg->p2 << PLL_PRIM_POSTDIV2_LSB);  
    // PD=0, VCOPD=0 — опора и VCO включены  
    pll_usb_hw->pwr = PLL_PWR_POSTDIVPD_BITS | PLL_PWR_DSMPD_BITS;  
  
    uint32_t timeout = 100000;  
    while (!(pll_usb_hw->cs & PLL_CS_LOCK_BITS) && --timeout)  
        tight_loop_contents();  
  
    if (!timeout) {  
        restore_interrupts(ints);  
        return false;  
    }  
  
    pll_usb_hw->pwr = 0;   // postdiv on  
    restore_interrupts(ints);  
  
    *out_hz = (uint32_t)((uint64_t)xosc * cfg->fbdiv /  
                         ((uint64_t)refdiv * cfg->p1 * cfg->p2));  
    return true;  
}  
  
// ----------------------------------------------------------------------------  
// DDSINIT — вход в режим передачи: pll_sys->384 МГц, домены на pll_sys  
// ----------------------------------------------------------------------------  
  
bool vfo_dds_enter(void) {    
    if (dds_inited) return true;    
    uint32_t xosc = (uint32_t)vhf_calibrated_xosc_hz();    
    
    // Паркуем Core 1: перестройка pll_sys + BAUDR ломает XIP на Core 1    
    bool parked = core_sync_park_core1(0);   // 0 = дефолт 200 мс    
    
    // Повышаем VREG ДО разгона (двухранговый сдвиг — как в tg_set_clk_sys)    
    vreg_set_voltage(DDS_SYS_VSEL);    
    busy_wait_us(500);                       // референс: 500 мкс на стабилизацию    
    
    // clk_peri -> pll_usb 48 МГц на время перестройки (как detach_peripheral_clock)    
    clock_configure(clk_peri, 0,    
                    CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,    
                    48000000u, 48000000u);    
    
    uint32_t ints = save_and_disable_interrupts();    
    bool ok = dds_set_pll_sys(DDS_SYS_FBDIV, DDS_SYS_P1, DDS_SYS_P2, DDS_SYS_HZ);    
    restore_interrupts(ints);    
    if (!ok) {    
        vreg_set_voltage(VREG_VOLTAGE_DEFAULT);    
        if (parked) core_sync_unpark_core1();    
        return false;    
    }    
  
    // clk_usb -> pll_sys/8 = 48 МГц (USB независим от pll_usb)  
    clock_configure(clk_usb, 0,  
                    CLOCKS_CLK_USB_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
                    DDS_SYS_HZ, DDS_USB_HZ);  
    // clk_adc -> pll_sys/8 = 48 МГц  
    clock_configure(clk_adc, 0,  
                    CLOCKS_CLK_ADC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
                    DDS_SYS_HZ, DDS_ADC_HZ);  
    // clk_rtc -> pll_sys/8192 = 46875 Гц (делитель целый)  
    clock_configure(clk_rtc, 0,  
                    CLOCKS_CLK_RTC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
                    DDS_SYS_HZ, DDS_RTC_HZ);  
    // clk_peri -> clk_sys (384 МГц — APB на полной скорости для дизера)  
    clock_configure(clk_peri, 0,  
                    CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
                    DDS_SYS_HZ, DDS_SYS_HZ);  
  
    if (parked) core_sync_unpark_core1();    
    dds_inited = true;    
    return true;    
}    
  
// ----------------------------------------------------------------------------  
// DDSNEAR — гибридный поиск (тот же перебор, что vfo_gp_find_nearest)  
// ----------------------------------------------------------------------------  
  
DdsPlan vfo_dds_find_nearest(uint32_t freq_hz) {  
    DdsPlan best; memset(&best, 0, sizeof(best));  
    DdsPlan best_clean; memset(&best_clean, 0, sizeof(best_clean));  
    best.err_hz = INT32_MAX; best_clean.err_hz = INT32_MAX;  
  
    uint64_t xosc = vhf_calibrated_xosc_hz();  
    uint64_t f = freq_hz;  
  
    // Перебор refdiv -> postdiv -> fbdiv. refdiv>1 даёт мелкий шаг VCO.  
    for (uint32_t refdiv = 1; refdiv <= 63; refdiv++) {  
        uint64_t ref_hz = xosc / refdiv;  
        if (ref_hz < 1000000u) break;          // вход VCO < 1 МГц — стоп  
        for (uint32_t p1 = 1; p1 <= 7; p1++) {  
            for (uint32_t p2 = 1; p2 <= p1; p2++) {   // p2<=p1: SDK требует  
                uint32_t pd = p1 * p2;  
                uint64_t fb_lo = (DDS_VCO_MIN_HZ + ref_hz - 1) / ref_hz;  
                uint64_t fb_hi = DDS_VCO_MAX_HZ / ref_hz;  
                uint64_t fb_need = (f * pd + ref_hz - 1) / ref_hz;  
                if (fb_need > fb_lo) fb_lo = fb_need;  
                if (fb_hi > 320) fb_hi = 320;  
                if (fb_lo < 16) fb_lo = 16;  
                if (fb_lo > fb_hi) continue;  
  
                for (uint32_t fb = (uint32_t)fb_lo; fb <= (uint32_t)fb_hi; fb++) {  
                    uint64_t pll_out = ref_hz * fb / pd;  
                    if (pll_out > DDS_PLL_OUT_MAX) continue;  
  
                    uint64_t fl = (pll_out * 256ULL) / f;  
                    uint64_t cand[4] = { fl, fl + 1,  
                                         fl & ~0xFFULL,  
                                         (fl & ~0xFFULL) + 256 };  
                    for (int c = 0; c < 4; c++) {  
                        uint64_t dq8 = cand[c];  
                        if (dq8 < 256 || dq8 > 0xFFFFFFULL) continue;  
                        if ((dq8 & 0xFFu) && dq8 < 512) continue; // дробь при int<2  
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
                        if (clean && err == 0) return best_clean;  
                    }  
                }  
            }  
        }  
    }  // refdiv  
  
    if (best_clean.valid && llabs(best_clean.err_hz) <= DDS_CLEAN_ERR_HZ)  
        return best_clean;  
    return best;  
}  
  
// ----------------------------------------------------------------------------  
// DDSRAW — применить раскладку: pll_usb + clk_gpout на pin  
// ----------------------------------------------------------------------------  
  
bool vfo_dds_tune_raw(uint8_t pin, const DdsPllConfig* pll) {  
    if (!pll) return false;  
    if (pll->refdiv < 1 || pll->refdiv > 63) return false;  
    if (pll->fbdiv < 16 || pll->fbdiv > 320) return false;  
    if (pll->p1 < 1 || pll->p1 > 7 || pll->p2 < 1 || pll->p2 > pll->p1) return false;  
    if (pll->gpout_div_q8 < 256u || pll->gpout_div_q8 > 0xFFFFFFu) return false;  
    if ((pll->gpout_div_q8 & 0xFFu) && pll->gpout_div_q8 < 512u) return false;  
    if (!dds_clk_for_pin(pin, &dds_clk_idx)) return false;  
    if (!dds_inited && !vfo_dds_enter()) return false;  
  
    uint32_t out_hz = 0;  
    if (!dds_set_pll_usb(pll, &out_hz)) return false;  
  
    dds_pll_out_hz = out_hz;  
    dds_pin = pin;  
    dds_carrier_hz = (double)out_hz * 256.0 / (double)pll->gpout_div_q8;  
  
    // clk_gpoutN -> pll_usb, делитель 24.8, enable  
    clock_configure(dds_clk_idx, 0,  
                    CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,  
                    out_hz, (uint32_t)lrint(dds_carrier_hz));  
    clocks_hw->clk[dds_clk_idx].div = pll->gpout_div_q8;  // точный делитель  
  
    dds_target_div_q8 = pll->gpout_div_q8;  
    dds_target_step   = 0;  
    dds_target_frac   = pll->gpout_div_q8 & 0xFFu;  
    dds_tone_changed  = true;  
  
    gpio_set_function(pin, GPIO_FUNC_GPCK);  
    dds_running = true;  
    vfo_dds_key(true);  
    return true;  
}  
  
// ----------------------------------------------------------------------------  
// Сетка тонов: для каждого тона свой div_q8 + параметры дизера  
// ----------------------------------------------------------------------------  
  
bool vfo_dds_grid(uint32_t base_hz, double step_hz, uint8_t ntones) {  
    if (ntones == 0 || ntones > DDS_MAX_TONES) return false;  
    if (!dds_running || dds_pll_out_hz == 0) return false;  
  
    dds_base_hz = base_hz;  
    dds_step_hz = step_hz;  
    dds_ntones  = ntones;  
  
    for (uint8_t t = 0; t < ntones; t++) {  
        double f = (double)base_hz + (double)t * step_hz;  
        // Идеальный делитель 24.8 для этого тона  
        double ideal = (double)dds_pll_out_hz * 256.0 / f;  
        uint32_t fl = (uint32_t)ideal;  
        if (fl < 256) fl = 256;  
        if (fl > 0xFFFFFFu) fl = 0xFFFFFFu;  
        if ((fl & 0xFFu) && fl < 512u) fl = 512;   // дробь при int<2 запрещена  
  
        DdsToneParams* tp = &dds_tones[t];  
        tp->div_q8 = fl;  
        // Остаток ниже LSB делителя -> шаг Брезенхэма для дизера (0..255)  
        double rem = ideal - (double)fl;           // 0..1  
        tp->dither_step = (uint32_t)(rem * 256.0 + 0.5);  
        tp->frac = fl & 0xFFu;  
        tp->f_act_hz = (double)dds_pll_out_hz * 256.0 / (double)fl;  
    }  
    return true;  
}  
  
// Смена тона: атомарная смена целевого div_q8 — Core1 подхватывает в poll.  
// Фаза непрерывна: делитель применяет новое значение на следующем такте.  
void vfo_dds_set_tone(uint8_t tone_index) {  
    if (tone_index >= dds_ntones) return;  
    const DdsToneParams* tp = &dds_tones[tone_index];  
    dds_target_div_q8 = tp->div_q8;  
    dds_target_step   = tp->dither_step;  
    dds_target_frac   = tp->frac;  
    dds_tone_changed  = true;  
}  
  
// ----------------------------------------------------------------------------  
// Дизер: одна итерация — вызывать из loop1() на Core 1 каждый цикл.  
// Σ-Δ первого порядка по Брезенхэму: накопитель err += step; при переполнении  
// div_q8++ на один такт. Средняя частота = pll_out/(div + step/256).  
// ----------------------------------------------------------------------------  
  
void __not_in_flash_func(vfo_dds_poll)(void) {  
    if (!dds_running) return;  
  
    static uint32_t l_div_q8 = 256;  
    static uint32_t l_step   = 0;  
    static uint32_t l_acc    = 0;  
    static uint32_t poll_cnt = 0;  
    static volatile uint32_t* div_reg = nullptr;  
  
    if (div_reg == nullptr) {  
        div_reg = &clocks_hw->clk[dds_clk_idx].div;  
    }  
  
    // Разряженный опрос смены тона (раз в 64 итерации — как в tg_poll)  
    if ((poll_cnt & ((1u << 6) - 1u)) == 0u) {  
        if (__builtin_expect(dds_tone_changed, 0)) {  
            l_div_q8 = dds_target_div_q8;  
            l_step   = dds_target_step;  
            if (dds_dither_reset) {  
                l_acc = 0;  
                dds_dither_reset = false;  
            }  
            dds_tone_changed = false;  
        }  
    }  
    poll_cnt++;  
  
    // Брезенхэм: накопитель 8 бит, переполнение -> +1 LSB делителя    
    uint32_t old = l_acc & 0xFFu;    
    l_acc = (l_acc + l_step) & 0xFFu;    
    uint32_t carry = (l_acc < old) ? 1u : 0u;    
    
    *div_reg = l_div_q8 + carry;    
}  
  
// Ключевание: enable/disable clk_gpout — пин уходит в Z, без глитчей SRC  
void vfo_dds_key(bool on) {  
    if (!dds_running) return;  
    if (on)  clocks_hw->clk[dds_clk_idx].ctrl |=  CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS;  
    else     clocks_hw->clk[dds_clk_idx].ctrl &= ~CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS;  
    dds_key_on = on;  
}  
  
// ----------------------------------------------------------------------------  
// DDSOFF — полный выход: gpout off, домены на pll_usb 48 МГц,  
// pll_sys -> 133 МГц, vsel -> дефолт  
// ----------------------------------------------------------------------------  
  
void vfo_dds_exit(void) {  
    if (dds_running) {  
        vfo_dds_key(false);  
        gpio_set_function(dds_pin, GPIO_FUNC_SIO);  
        gpio_set_dir(dds_pin, GPIO_IN);  
        dds_running = false;  
    }  
    if (!dds_inited) return;  
  
    // pll_usb -> номинал 48 МГц (clk_usb/adc/rtc/peri возвращаем на него)  
    pll_init(pll_usb, 1, 1200000000u, DDS_USB_NOM_P1, DDS_USB_NOM_P2);  
  
    clock_configure(clk_usb, 0,  
                    CLOCKS_CLK_USB_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,  
                    48000000u, 48000000u);  
    clock_configure(clk_adc, 0,  
                    CLOCKS_CLK_ADC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,  
                    48000000u, 48000000u);  
    clock_configure(clk_rtc, 0,  
                    CLOCKS_CLK_RTC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,  
                    48000000u, DDS_RTC_HZ);  
    clock_configure(clk_peri, 0,  
                    CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,  
                    48000000u, 48000000u);  
  
    // pll_sys -> номинал 133 МГц, затем vsel -> дефолт (ПОСЛЕ снижения частоты)    
    bool parked = core_sync_park_core1(0);    
    uint32_t ints = save_and_disable_interrupts();    
    dds_set_pll_sys(DDS_SYS_NOM_FBDIV, DDS_SYS_NOM_P1, DDS_SYS_NOM_P2,    
                    DDS_SYS_NOM_HZ);    
    restore_interrupts(ints);    
    if (parked) core_sync_unpark_core1();    
    
    busy_wait_us(100);                       // референс: пауза перед снижением vsel    
    vreg_set_voltage(VREG_VOLTAGE_DEFAULT);    
  
    dds_inited = false;  
}

void vfo_dds_release(void) {    
    if (!dds_running) return;    
    hw_clear_bits(&clocks_hw->clk[dds_clk_idx].ctrl, CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS);    
    dds_running = false;    
}  

double vfo_dds_carrier_hz(void) { return dds_carrier_hz; }  
bool   vfo_dds_running(void)    { return dds_running; }  
bool   vfo_dds_inited(void)     { return dds_inited; }
