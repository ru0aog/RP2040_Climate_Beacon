/**  
 * ============================================================================  
 *  vfo_1tone.cpp — односигнальный DDS-тонгенератор на PLL_USB + CLOCK_GPOUT  
 *  
 *  Отличия от vfo_gpout:      
 *   - pll_sys разгоняется до 192 МГц ПОСТОЯННО (vsel=1.15 В):      
 *     vfo_1tone_enter() вызывается один раз из setup() ДО TinyUSB —      
 *     clk_usb пересаживается на pll_sys/4 до старта стека, отвала нет;      
 *     дизер на Core 1 работает быстрее, спуры отодвинуты дальше;      
 *   - калибровка XOSC отключена: все расчёты от номинала 12 МГц;      
 *   - сетка тонов: каждому тону свой div_q8 + параметры дизера;  
 *   - vfo_1tone_poll() пишет clk_gpout.div каждую итерацию (Σ-Δ по Брезенхэму);  
 *   - фаза непрерывна: смена div применяется на следующем такте без сброса.  
 * ============================================================================  
 */  
#include "vfo_1tone.h"  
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
  
// Обходочка: 0 = дизер выключен, частота притягивается к ближайшему    
// узлу div_q8 (округление ideal до целого, step=0).    
// 1 = MASH-1-1 активен.    
#define DDS_DITHER_EN  0  

// ----------------------------------------------------------------------------  
// Константы доменов  
// ----------------------------------------------------------------------------  

// Единственное определение в прошивке (vfo_vhf.cpp переехал в old/).  
// Калибровка отключена: возвращаем номинал кварца.  
double calibrated_xosc_hz(void) {  
    return 12000235.0;   // калибровка отключена (измерено: +23.5 ppm на 100 МГц)
}  

// pll_usb номинал: 12*100/(5*5) = 48 МГц, VCO = 1200 МГц  
#define DDS_USB_NOM_FBDIV  100u  
#define DDS_USB_NOM_P1     5u  
#define DDS_USB_NOM_P2     5u  
  
// Домены при clk_sys=192 МГц    
#define DDS_USB_HZ      48000000u    // 192/4    
#define DDS_ADC_HZ      48000000u    // 192/4    
#define DDS_RTC_HZ      46875u       // 192e6/4096 = 46875 ровно    
  
// ----------------------------------------------------------------------------  
// Состояние  
// ----------------------------------------------------------------------------  
  
static bool     dds_inited   = false;  // домены пересажены, ядро на 192 МГц    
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
static volatile uint32_t dds_target_step   = 0;    // шаг MASH-1-1, 32 бит    
static volatile uint32_t dds_target_frac   = 0;    // базовая frac-часть    
static volatile bool     dds_tone_changed  = false;    
static volatile bool     dds_dither_reset  = false;  // только при tune_raw    
  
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
    uint32_t xosc = (uint32_t)calibrated_xosc_hz();  
  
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
    uint32_t xosc = (uint32_t)calibrated_xosc_hz();  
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
// DDSINIT — вход в режим передачи: pll_sys->192 МГц, домены на pll_sys    
// ----------------------------------------------------------------------------  
  
bool vfo_1tone_enter(void) {    
    if (dds_inited) return true;    
    uint32_t xosc = (uint32_t)calibrated_xosc_hz();    
    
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
  
    // clk_usb -> pll_sys/4 = 48 МГц (192/4)    
    clock_configure(clk_usb, 0,  
                    CLOCKS_CLK_USB_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
                    DDS_SYS_HZ, DDS_USB_HZ);  
    busy_wait_us(50);                    // клок стабилизировался      
  
    clock_configure(clk_adc, 0,    
                    CLOCKS_CLK_ADC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
                    DDS_SYS_HZ, DDS_ADC_HZ);  
    // clk_rtc -> pll_sys/8192 = 46875 Гц (делитель целый)  
    clock_configure(clk_rtc, 0,  
                    CLOCKS_CLK_RTC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
                    DDS_SYS_HZ, DDS_RTC_HZ);  
    // clk_peri -> XOSC 12 МГц на весь сеанс: pll_usb — RF-синтезатор,  
    // dds_set_pll_usb сбрасывает его при каждом DDSRAW — APB не должна  
    // зависеть от него. Дизер пишет в clocks_hw (домен clk_sys) —  
    // скорость записи от clk_peri не зависит.  
    clock_configure(clk_peri, 0,  
                    CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,  
                    12000000u, 12000000u);  
  
    if (parked) core_sync_unpark_core1();    
    dds_inited = true;    
    return true;    
}    
  
// ----------------------------------------------------------------------------  
// DDSNEAR — гибридный поиск (тот же перебор, что vfo_gp_find_nearest)  
// ----------------------------------------------------------------------------  
  
DdsPlan vfo_1tone_find_nearest(uint32_t freq_hz) {  
    DdsPlan best; memset(&best, 0, sizeof(best));  
    DdsPlan best_clean; memset(&best_clean, 0, sizeof(best_clean));  
    best.err_hz = INT32_MAX; best_clean.err_hz = INT32_MAX;  
  
    uint64_t xosc = calibrated_xosc_hz();  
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
                    // Идеальный делитель 24.8 для этой частоты — нужен  
                    // для остатка дизера (16 бит, как в vfo_1tone_grid)  
                    double ideal = (double)pll_out * 256.0 / (double)f;  
                    for (int c = 0; c < 4; c++) {    
                        uint64_t dq8 = cand[c];    
                        if (dq8 < 256 || dq8 > 0xFFFFFFULL) continue;    
                        if ((dq8 & 0xFFu) && dq8 < 512) continue; // дробь при int<2    
                        // Эффективный делитель с дизером: dq8 + step/65536.  
                        // Дизер только добавляет (carry -> +1 LSB), поэтому  
                        // при rem<0 притянуть вниз нельзя — step=0.  
                        double rem = ideal - (double)dq8;          // -1..+1        
                        uint32_t st = 0;        
                        if (rem >= 1.0 - 1e-9) {                   // rem~1: перенос в div          
                            dq8 += 1;          
                            if (dq8 > 0xFFFFFFULL) continue;       // вышли за 24.8          
                            if ((dq8 & 0xFFu) && dq8 < 512) continue; // дробь при int<2      
                            st = 0;          
                        } else if (rem > 0.0) {        
                            st = (uint32_t)(rem * 4294967296.0 + 0.5);        
                            if (st == 0u) st = 1u;                 // rem>0 -> минимум 1        
                        }        
                        // Snap-to-clean: остаток < ~0.4% LSB — не дизерим        
                        if (st < (1u << 24)) st = 0;        
#if !DDS_DITHER_EN    
                        st = 0;   // обходочка: ближайший узел div_q8, без дизера    
#endif    
                        double eff = (double)dq8 + (double)st / 4294967296.0;    
                        uint64_t fa = (uint64_t)((double)pll_out * 256.0 / eff + 0.5);  
                        int64_t err = (int64_t)fa - (int64_t)f;    
                        uint64_t aerr = (err < 0) ? (uint64_t)(-err) : (uint64_t)err;  
                        bool clean = ((dq8 & 0xFFu) == 0);  
  
                        if (aerr < (uint64_t)llabs(best.err_hz)) {    
                            best.pll.refdiv = refdiv; best.pll.fbdiv = fb;    
                            best.pll.p1 = p1; best.pll.p2 = p2;    
                            best.pll.gpout_div_q8 = (uint32_t)dq8;    
                            best.pll.dither_step = st;    
                            best.f_act_hz = (uint32_t)fa;    
                            best.err_hz = (int32_t)err;    
                            best.clean = clean; best.valid = true;    
                        }    
                        if (clean && aerr < (uint64_t)llabs(best_clean.err_hz)) {    
                            best_clean.pll.refdiv = refdiv; best_clean.pll.fbdiv = fb;    
                            best_clean.pll.p1 = p1; best_clean.pll.p2 = p2;    
                            best_clean.pll.gpout_div_q8 = (uint32_t)dq8;    
                            best_clean.pll.dither_step = st;    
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
  
bool vfo_1tone_tune_raw(uint8_t pin, const DdsPllConfig* pll) {  
    if (!pll) return false;  
    if (pll->refdiv < 1 || pll->refdiv > 63) return false;  
    if (pll->fbdiv < 16 || pll->fbdiv > 320) return false;  
    if (pll->p1 < 1 || pll->p1 > 7 || pll->p2 < 1 || pll->p2 > pll->p1) return false;  
    if (pll->gpout_div_q8 < 256u || pll->gpout_div_q8 > 0xFFFFFFu) return false;  
    if ((pll->gpout_div_q8 & 0xFFu) && pll->gpout_div_q8 < 512u) return false;  
    if (!dds_clk_for_pin(pin, &dds_clk_idx)) return false;  
    if (!dds_inited) return false;   // enter — только из setup(), до TinyUSB  
  
    uint32_t out_hz = 0;  
    if (!dds_set_pll_usb(pll, &out_hz)) return false;  
  
    dds_pll_out_hz = out_hz;        
    dds_pin = pin;        
    // f_act с дизером: pll_out/(div_q8 + step/2^32) — совпадает с plan.f_act      
    dds_carrier_hz = (double)out_hz * 256.0 /      
                     ((double)pll->gpout_div_q8 + (double)pll->dither_step / 4294967296.0);           
    
    // clk_gpoutN -> pll_usb, делитель 24.8, enable    
    clock_configure(dds_clk_idx, 0,    
                    CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,    
                    out_hz, (uint32_t)lrint(dds_carrier_hz));    
    clocks_hw->clk[dds_clk_idx].div = pll->gpout_div_q8;  // точный делитель    
    
    dds_target_div_q8 = pll->gpout_div_q8;      
#if DDS_DITHER_EN    
    dds_target_step   = pll->dither_step;   // дизер из солвера    
#else    
    dds_target_step   = 0;                  // обходочка: статичный делитель    
#endif    
    dds_target_frac   = pll->gpout_div_q8 & 0xFFu;    
    dds_dither_reset  = true;               // накопитель с нуля на новой раскладке    
    dds_tone_changed  = true;    
  
    gpio_set_function(pin, GPIO_FUNC_GPCK);  
    dds_running = true;  
    vfo_1tone_key(true);  
    return true;  
}  
  
// ----------------------------------------------------------------------------  
// Сетка тонов: для каждого тона свой div_q8 + параметры дизера  
// ----------------------------------------------------------------------------  
  
bool vfo_1tone_grid(uint32_t base_hz, double step_hz, uint8_t ntones) {  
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
#if !DDS_DITHER_EN    
        if (ideal - (double)fl >= 0.5) fl += 1u;   // ближайший узел, не floor    
#endif    
        if (fl < 256) fl = 256;    
        if (fl > 0xFFFFFFu) fl = 0xFFFFFFu;    
        if ((fl & 0xFFu) && fl < 512u) fl = 512;   // дробь при int<2 запрещена    
  
        DdsToneParams* tp = &dds_tones[t];      
        tp->div_q8 = fl;      
        // Остаток ниже LSB делителя -> шаг MASH-1-1, 32 бит      
        double rem = ideal - (double)fl;           // 0..1        
        uint32_t st = 0;        
        if (rem >= 1.0 - 1e-9) {                   // rem~1: перенос в div        
            tp->div_q8 = fl + 1u;        
            if (tp->div_q8 > 0xFFFFFFu) tp->div_q8 = 0xFFFFFFu;    
        } else if (rem > 0.0) {        
            st = (uint32_t)(rem * 4294967296.0 + 0.5);        
            if (st == 0u) st = 1u;                 // rem>0 -> минимум 1    
        }        
        if (st < (1u << 24)) st = 0;               // snap-to-clean      
#if !DDS_DITHER_EN    
        st = 0;   // обходочка: ближайший узел div_q8    
#endif    
        tp->dither_step = st;        
        tp->frac = tp->div_q8 & 0xFFu;      
        // Средняя частота с учётом дизера: pll_out/(div + step/2^32)        
        tp->f_act_hz = (double)dds_pll_out_hz * 256.0 /        
                       ((double)tp->div_q8 + (double)st / 4294967296.0);          
    }  
    return true;  
}  
  
// Смена тона: атомарная смена целевого div_q8 — Core1 подхватывает в poll.  
// Фаза непрерывна: делитель применяет новое значение на следующем такте.  
void vfo_1tone_set_tone(uint8_t tone_index) {  
    if (tone_index >= dds_ntones) return;  
    const DdsToneParams* tp = &dds_tones[tone_index];  
    dds_target_div_q8 = tp->div_q8;        
#if DDS_DITHER_EN    
    dds_target_step   = tp->dither_step;        
#else    
    dds_target_step   = 0;    
#endif    
    dds_target_frac   = tp->frac;      
    // Накопители MASH НЕ сбрасываем: смена тона фазово-непрерывна,    
    // сброс давал бы всплеск фазы на каждом FSK-переходе.    
    dds_tone_changed  = true;      
}  
  
// ----------------------------------------------------------------------------  
// Дизер: одна итерация — вызывать из loop1() на Core 1 каждый цикл.    
// MASH-1-1 (2-й порядок): коррекция -1..+2 LSB фракции делителя.    
// Средняя частота = pll_out/(div + step/2^32).      
// ----------------------------------------------------------------------------  
  
// MASH-1-1 (2-й порядок), порт уравнений из old/tonegen.cpp:    
//   carry1 = overflow(acc1 += step)    
//   carry2 = overflow(acc2 += acc1)      // acc2 интегрирует ОСТАТОК 1-й ступени    
//   correction = carry1 + carry2 - carry2_prev   // -1..+2 LSB фракции    
// Накопители 32 бита -> разрешение f/(div*2^32); noise shaping выносит    
// шум квантования в ВЧ, где он фильтруется. Накопители живут между тонами    
// (фазово-непрерывный FSK), сброс — только при новой раскладке (tune_raw).    
void __not_in_flash_func(vfo_1tone_poll)(void) {    
    if (!dds_running) return;    
    
    static uint32_t l_div_q8     = 256;    
    static uint32_t l_step       = 0;    
    static uint32_t l_acc1       = 0;    
    static uint32_t l_acc2       = 0;    
    static uint32_t l_carry2_prv = 0;    
    static uint32_t poll_cnt     = 0;    
    static volatile uint32_t* div_reg = nullptr;    
    
    if (div_reg == nullptr) {    
        div_reg = &clocks_hw->clk[dds_clk_idx].div;    
    }    
    
    // Разряженный опрос смены тона (раз в 64 итерации — как в tg_poll)    
    if ((poll_cnt & ((1u << 6) - 1u)) == 0u) {    
        if (__builtin_expect(dds_tone_changed, 0)) {      
            div_reg  = &clocks_hw->clk[dds_clk_idx].div;      
            l_div_q8 = dds_target_div_q8;      
            l_step   = dds_target_step;      
            if (dds_dither_reset) {          // только tune_raw    
                l_acc1 = 0; l_acc2 = 0; l_carry2_prv = 0;    
                dds_dither_reset = false;    
            }    
            dds_tone_changed = false;    
        }    
    }    
    poll_cnt++;    
    
    if (!l_step) {                    // CLEAN-тон: делитель статичен    
        *div_reg = l_div_q8;    
        return;    
    }    
    
    // MASH-1-1: вторая ступень интегрирует остаток первой    
    uint32_t carry1 = __builtin_add_overflow(l_acc1, l_step, &l_acc1) ? 1u : 0u;    
    uint32_t carry2 = __builtin_add_overflow(l_acc2, l_acc1, &l_acc2) ? 1u : 0u;    
    int32_t corr = (int32_t)carry1 + (int32_t)carry2 - (int32_t)l_carry2_prv;    
    l_carry2_prv = carry2;    
    
    // corr в -1..+2; применяем к младшим 8 битам делителя с переносом    
    int32_t div = (int32_t)l_div_q8 + corr;    
    if (div < 512) div = 512;         // дробь при int<2 запрещена    
    if (div > 0xFFFFFF) div = 0xFFFFFF;    
    *div_reg = (uint32_t)div;    
}    
  
// Ключевание: enable/disable clk_gpout — пин уходит в Z, без глитчей SRC  
void vfo_1tone_key(bool on) {  
    if (!dds_running) return;  
    if (on)  clocks_hw->clk[dds_clk_idx].ctrl |=  CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS;  
    else     clocks_hw->clk[dds_clk_idx].ctrl &= ~CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS;  
    dds_key_on = on;  
}  
  
// ----------------------------------------------------------------------------  
// DDSOFF — полный выход: gpout off, домены на pll_usb 48 МГц,  
// pll_sys -> 133 МГц, vsel -> дефолт  
// ----------------------------------------------------------------------------  
  
void vfo_1tone_exit(void) {    
    // Гасим несущую и отпускаем пин    
    if (dds_running) {    
        vfo_1tone_key(false);    
        gpio_set_function(dds_pin, GPIO_FUNC_SIO);    
        gpio_set_dir(dds_pin, GPIO_IN);    
        dds_running = false;    
    }    
    if (!dds_inited) return;    
    
    // pll_usb -> номинал 48 МГц. clk_peri уже на XOSC (с enter),    
    // clk_usb/adc/rtc на pll_sys — сброс pll_usb никому не мешает.    
    pll_init(pll_usb, 1, 1200000000u, DDS_USB_NOM_P1, DDS_USB_NOM_P2);    
    
    // pll_sys остаётся на 384 МГц, vsel на 1.30 В — разгон постоянный.  
    // dds_inited НЕ сбрасываем: enter выполняется один раз из setup(),  
    // повторный вызов при живом USB пересадил бы clk_usb и уронил порт.  
}  

void vfo_1tone_release(void) {    
    if (!dds_running) return;    
    hw_clear_bits(&clocks_hw->clk[dds_clk_idx].ctrl, CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS);    
    dds_running = false;    
}  

double vfo_1tone_carrier_hz(void) { return dds_carrier_hz; }    
bool   vfo_1tone_running(void)    { return dds_running; }    
bool   vfo_1tone_inited(void)     { return dds_inited; }  
  
// Доступ к сетке тонов: параметры тона idx (div_q8, dither_step, f_act_hz).  
// false — сетка не построена или idx вне диапазона.  
bool vfo_1tone_tone_params(uint8_t idx, DdsToneParams* out) {  
    if (!out || idx >= dds_ntones) return false;  
    *out = dds_tones[idx];  
    return true;  
}  
  
uint8_t vfo_1tone_tone_count(void) { return dds_ntones; }  

// ============================================================================  
// VfoEngine-обёртка: бэкенд DDS для vfo.cpp (RTTY/CW идут через vfo_tone())  
// ============================================================================  
#include "vfo_iface.h"  
  
#ifndef DDS_GPOUT_PIN  
#define DDS_GPOUT_PIN 21        // пин несущей по умолчанию (GP21)  
#endif  
  
static bool dds_eng_init(void) {  
    // enter уже выполнен из setup() до TinyUSB; здесь только проверка  
    return vfo_1tone_inited();  
}  
  
static bool dds_eng_prepare_grid(uint64_t base_mHz, uint64_t step_mHz, uint8_t ntones) {  
    uint32_t base_hz = (uint32_t)(base_mHz / 1000ULL);  
    double   step_hz = (double)step_mHz / 1000.0;  
    // Автотюн pll_usb под тон 0, затем сетка поверх активной раскладки  
    DdsPlan plan = vfo_1tone_find_nearest(base_hz);  
    if (!plan.valid) return false;  
    if (!vfo_1tone_tune_raw(DDS_GPOUT_PIN, &plan.pll)) return false;  
    return vfo_1tone_grid(base_hz, step_hz, ntones);  
}  
  
static bool dds_eng_start(void) {  
    if (!vfo_1tone_running()) return false;  
    vfo_1tone_set_tone(0);        // несущая = тон 0  
    vfo_1tone_key(true);  
    return true;  
}  
  
static void dds_eng_stop(void) {  
    vfo_1tone_key(false);         // gpout off, раскладка pll_usb сохраняется  
}  
  
static bool dds_eng_set_tone(uint8_t idx) {  
    if (!vfo_1tone_running()) return false;  
    vfo_1tone_set_tone(idx);      // атомарная смена div_q8, фаза непрерывна  
    return true;  
}  
  
static void dds_eng_poll(void) { /* дизер крутится в vfo_1tone_poll() на Core 1 */ }  
  
static bool dds_eng_is_ready(void) { return vfo_1tone_inited(); }  
  
static uint64_t dds_eng_actual_mHz(void) {  
    return (uint64_t)(vfo_1tone_carrier_hz() * 1000.0);  
}  
  
static const VfoEngine s_dds_engine = {  
    dds_eng_init, dds_eng_prepare_grid, dds_eng_start, dds_eng_stop,  
    dds_eng_set_tone, dds_eng_poll, dds_eng_is_ready, dds_eng_actual_mHz  
};  
  
const VfoEngine* vfo_engine_dds(void) { return &s_dds_engine; }

