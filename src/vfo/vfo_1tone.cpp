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
 *   - одна несущая: tune_raw задаёт div_q8 + шаг дизера;    
 *   - vfo_1tone_poll() пишет clk_gpout.div каждую итерацию (MASH-1-1,    
 *     отключаемо через DDS_DITHER_EN);    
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
#define DDS_DITHER_EN  1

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
  
// Атомарный снимок делителя несущей (Core0 пишет, Core1 читает)    
static volatile uint32_t dds_target_div_q8 = 256;      
static volatile uint32_t dds_target_step   = 0;    // шаг MASH-1-1, 32 бит      
static volatile bool     dds_tone_changed  = false;      
static volatile bool     dds_dither_reset  = false;  // только при tune_raw      

// Сетка тонов FSK: общий pll_out, у каждого тона свой div_q8 + step.  
// Переключение — через dds_target_* без сброса накопителей (фаза непрерывна).  
#define DDS_MAX_TONES 8  
static uint8_t  dds_ntones = 0;  
static uint32_t dds_tone_div_q8[DDS_MAX_TONES];  
static uint32_t dds_tone_step[DDS_MAX_TONES];  
static double   dds_tone_hz[DDS_MAX_TONES];  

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
    uint64_t best_score = UINT64_MAX;    
    uint64_t best_clean_score = UINT64_MAX;    
  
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
                        // Гейт на малый делитель: при D<D_min один LSB frac    
                        // = f/(256*D) слишком велик для FSK. Адаптивно:    
                        // если pll_out_max/f < 16 (ВЧ, ~47+ МГц), порог    
                        // опускается до физически достижимого D_max —    
                        // иначе на 50 МГц нет ни одного кандидата.    
                        // d_min = D_max - 1: на частотах, где D_max целое  
                        // (46.85 МГц -> 16.0), гейт D>=16 оставлял окно  
                        // pll_out в ~0.4 МГц -> "нет решения". Запас в 1  
                        // даёт ~47 МГц окна, swing растёт незначительно.  
                        uint32_t d_min = (uint32_t)(DDS_PLL_OUT_MAX / f);      
                        if (d_min > 16) d_min = 16;      
                        if (d_min > 2)  d_min -= 1;      
                        if (d_min < 2)  d_min = 2;      
                        if (dq8 < d_min * 256u) continue;      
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
                        // Snap-to-clean: остаток < ~1.5% LSB — не дизерим.  
                        // Калиброванный XOSC (+23 ppm) сдвигает ideal с целого  
                        // узла на ~0.003 — без широкого snap чистый тон  
                        // превращается в дизерный «холм».  
                        if (st < (1u << 26)) st = 0;  
                        else if (st > (0xFFFFFFFFu - (1u << 26))) {  
                            dq8 += 1;                 // rem~1 снизу: перенос  
                            if (dq8 > 0xFFFFFFULL) continue;  
                            if ((dq8 & 0xFFu) && dq8 < 512) continue;  
                            st = 0;  
                        }        
#if !DDS_DITHER_EN    
                        st = 0;   // обходочка: ближайший узел div_q8, без дизера    
#endif    
                        double eff = (double)dq8 + (double)st / 4294967296.0;      
                        uint64_t fa = (uint64_t)((double)pll_out * 256.0 / eff + 0.5);    
                        int64_t err = (int64_t)fa - (int64_t)f;      
                        uint64_t aerr = (err < 0) ? (uint64_t)(-err) : (uint64_t)err;    
                        bool clean = ((dq8 & 0xFFu) == 0);    
    
                        // Скоринг как в vfo_dds: ошибка частоты + штраф за      
                        // дизер. step_dist = расстояние step до ближайшего      
                        // целого узла (0..2^31). step=0 -> чистый статичный      
                        // делитель; step~2^31 -> максимальный «холм».      
                        // Вес усилен: сдвиг >>14 — 1% LSB (~43 млн) ~ +2600 ед.    
                        // Узел с малым step побеждает даже ценой ошибки в    
                        // десятки Гц — для FSK 170 Гц это приемлемо, а полка    
                        // дизера критичнее точности несущей.    
                        // Мягкий потолок ошибки: ±20 кГц — отсекает совсем  
                        // дикие промахи, но пропускает step=0-узлы с err в  
                        // единицы кГц. Чистая линия важнее точности несущей:  
                        // на 2м дизерный тон = шумовой горб (swing~113 кГц).  
                        if (aerr > 20000) continue;  
                        uint64_t step_dist = (st < (0xFFFFFFFFu - st))        
                                             ? st : (0xFFFFFFFFu - st);        
                        uint64_t score = aerr + (step_dist >> 14);        
                        // Жёсткий штраф: frac==0 при step!=0 — худший случай    
                        // (как в vfo_dds: frac=0 + step>0 -> +1<<42).    
                        if (clean && st != 0) score += (1ULL << 30);    
    
                        if (score < best_score) {      
                            best_score = score;  
                            best.pll.refdiv = refdiv; best.pll.fbdiv = fb;    
                            best.pll.p1 = p1; best.pll.p2 = p2;    
                            best.pll.gpout_div_q8 = (uint32_t)dq8;    
                            best.pll.dither_step = st;    
                            best.f_act_hz = (uint32_t)fa;    
                            best.err_hz = (int32_t)err;    
                            best.clean = clean; best.valid = true;    
                        }    
                        if (clean && score < best_clean_score) {      
                            best_clean_score = score;  
                            best_clean.pll.refdiv = refdiv; best_clean.pll.fbdiv = fb;    
                            best_clean.pll.p1 = p1; best_clean.pll.p2 = p2;    
                            best_clean.pll.gpout_div_q8 = (uint32_t)dq8;    
                            best_clean.pll.dither_step = st;    
                            best_clean.f_act_hz = (uint32_t)fa;    
                            best_clean.err_hz = (int32_t)err;    
                            best_clean.clean = true; best_clean.valid = true;    
                        }    
                        if (clean && err == 0 && st == 0) return best_clean;    
                    }  
                }  
            }  
        }  
    }  // refdiv  
  
    // CLEAN-ветка принимается только с нулевым step — иначе это    
    // дизерный узел с целым frac, который даёт «холм» хуже обычного.    
    if (best_clean.valid && best_clean.pll.dither_step == 0 &&    
        llabs(best_clean.err_hz) <= DDS_CLEAN_ERR_HZ)    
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
    dds_dither_reset  = true;               // накопитель с нуля на новой раскладке      
    dds_tone_changed  = true;      
    
    Serial.printf("[1T] pin=%u pll_out=%lu div_q8=%lu (%lu.%03lu) step=%lu %s\n",  
                (unsigned)pin, (unsigned long)out_hz,  
                (unsigned long)pll->gpout_div_q8,  
                (unsigned long)(pll->gpout_div_q8 >> 8),  
                (unsigned long)(((pll->gpout_div_q8 & 0xFF) * 1000) / 256),  
                (unsigned long)pll->dither_step,  
                (pll->dither_step == 0) ? "STATIC" : "DITHER");  
    
    gpio_set_function(pin, GPIO_FUNC_GPCK);    
    dds_running = true;  
    vfo_1tone_key(true);  
    return true;  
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
    
    // pll_sys остаётся на DDS_SYS_HZ (192 МГц), vsel на DDS_SYS_VSEL —  
    // разгон постоянный.  
    // dds_inited НЕ сбрасываем: enter выполняется один раз из setup(),  
    // повторный вызов при живом USB пересадил бы clk_usb и уронил порт.  
}  

void vfo_1tone_release(void) {    
    if (!dds_running) return;    
    hw_clear_bits(&clocks_hw->clk[dds_clk_idx].ctrl, CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS);    
    dds_running = false;    
}  

void vfo_1tone_init_lite(void) {  
    dds_inited = true;   // backend доступен; pll_sys остаётся как есть (133 МГц)  
}  

double vfo_1tone_carrier_hz(void) { return dds_carrier_hz; }    
bool   vfo_1tone_running(void)    { return dds_running; }    
bool   vfo_1tone_inited(void)     { return dds_inited; }  
  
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
    if (ntones == 0 || ntones > DDS_MAX_TONES) return false;  
    uint32_t base_hz = (uint32_t)(base_mHz / 1000ULL);  
  
    // Minimax по опорным точкам: find_nearest от каждого тона сетки,  
    // для каждого кандидата pll_out считаем step всех тонов и берём  
    // pll_out, где ХУДШИЙ step_dist минимален — все тона дизерят  
    // умеренно вместо одного чистого и одного шумного (step~0.97).  
    uint64_t xosc = calibrated_xosc_hz();  
    DdsPlan   plan; memset(&plan, 0, sizeof(plan));  
    uint64_t  pll_out = 0;  
    uint32_t  best_worst = 0xFFFFFFFFu;  
  
    // Опорные точки с шагом step/2: тоны сетки + середины между ними —  
    // больше кандидатов pll_out, выше шанс малого worst_step.  
    for (uint8_t a = 0; a < 2u * ntones; a++) {    
        uint32_t anchor_hz = (uint32_t)((base_mHz + step_mHz * a / 2) / 1000ULL);    
        DdsPlan cand = vfo_1tone_find_nearest(anchor_hz);    
        if (!cand.valid) continue;  
  
        // Та же формула, что в dds_set_pll_usb: умножение ДО деления.  
        // (xosc/refdiv)*fbdiv усекает дробь до умножения — pll_out  
        // расходится с реальным на десятки Гц, и таблица step  
        // перестаёт соответствовать железу.  
        uint64_t c_out = (xosc * cand.pll.fbdiv) /  
                         ((uint64_t)cand.pll.refdiv * cand.pll.p1 * cand.pll.p2);  
        if (c_out == 0) continue;  
  
        // Худший step_dist по всем тонам при этом pll_out.  
        // Snap применяем ТО ЖЕ, что в таблице ниже — иначе worst_step  
        // не соответствует реально записанным step.  
        uint32_t worst = 0;    
        bool cand_ok = true;  
        for (uint8_t i = 0; i < ntones; i++) {    
            double f_i = (double)(base_mHz + step_mHz * i) / 1000.0;    
            double ideal = (double)c_out * 256.0 / f_i;    
            uint64_t dq8 = (uint64_t)ideal;    
            double rem = ideal - (double)dq8;    
            uint32_t st = 0;  
            if (rem >= 1.0 - 1e-9) { dq8 += 1; st = 0; }  
            else if (rem > 0.0) {  
                st = (uint32_t)(rem * 4294967296.0 + 0.5);  
                if (st == 0u) st = 1u;  
            }  
            // Snap кандидата — по его собственному c_out (Δstep зависит от pll_out)  
            uint32_t c_snap = (1u << 26);  
            if (ntones > 1 && step_mHz > 0) {  
                double ds = 256.0 * (double)c_out * ((double)step_mHz / 1000.0) /  
                            (f_i * f_i);  
                uint32_t lm = (uint32_t)(ds / 4.0);  
                if (lm < c_snap) c_snap = lm;  
                if (c_snap < (1u << 20)) c_snap = (1u << 20);  
            }  
            if (st < c_snap) st = 0;  
            else if (st > (0xFFFFFFFFu - c_snap)) { dq8 += 1; st = 0; }  
            if (dq8 < 256 || dq8 > 0xFFFFFFULL) { cand_ok = false; break; }    
            if ((dq8 & 0xFFu) && dq8 < 512) { cand_ok = false; break; }    
            // Тот же адаптивный гейт D_min, что в find_nearest —    
            // иначе minimax отбросит кандидата, которого солвер принял.    
            uint32_t d_min = (uint32_t)(DDS_PLL_OUT_MAX / (uint64_t)(f_i + 0.5));      
            if (d_min > 16) d_min = 16;      
            if (d_min > 2)  d_min -= 1;      
            if (d_min < 2)  d_min = 2;      
            if (dq8 < d_min * 256u) { cand_ok = false; break; }      
            uint32_t dist = (st < (0xFFFFFFFFu - st)) ? st : (0xFFFFFFFFu - st);    
            if (dist > worst) worst = dist;    
        }    
        if (!cand_ok) continue;  
        if (worst < best_worst) {  
            best_worst = worst;  
            plan = cand;  
            pll_out = c_out;  
        }  
    }  
    if (!plan.valid) return false;  
  
    Serial.printf("[1T] grid: base=%lu Hz pll_out=%lu worst_step=%lu\n",  
                  (unsigned long)base_hz, (unsigned long)pll_out,  
                  (unsigned long)best_worst);  
  
    // Динамический snap: не шире четверти разноса тонов в единицах step,  
    // иначе соседние тона снапятся в один step=0 и слипнутся (101 МГц:  
    // разнос 170 Гц ~ 2.6e7 step, а 1<<26 = 6.7e7 — оба снапнулись в 0).  
    // Δstep = 256·pll_out·step_hz / f²; snap_lim = min(1<<26, Δstep/4).  
    double step_hz_d = (double)step_mHz / 1000.0;  
    double f_base_d  = (double)base_hz;  
    uint32_t snap_lim = (1u << 26);  
    if (ntones > 1 && step_hz_d > 0.0) {  
        double dstep = 256.0 * (double)pll_out * step_hz_d /  
                       (f_base_d * f_base_d);  
        uint32_t lim = (uint32_t)(dstep / 4.0);  
        if (lim < snap_lim) snap_lim = lim;  
        if (snap_lim < (1u << 20)) snap_lim = (1u << 20);  // не уже ~0.000024  
    }  
  
    // Для каждого тона — свой div_q8 + step при том же pll_out    
    for (uint8_t i = 0; i < ntones; i++) {    
        double f_i = (double)(base_mHz + (uint64_t)i * step_mHz) / 1000.0;    
        uint64_t dq8;    
        uint32_t st;    
        if (ntones == 1) {    
            // Одиночный тон (CW): берём div_q8/step прямо из плана солвера —    
            // тот же узел, что DDSNEAR (step=0 STATIC, чистая иголка).    
            // Пересчёт от pll_out давал бы дизерный step и шумовой горб.    
            dq8 = plan.pll.gpout_div_q8;    
            st  = plan.pll.dither_step;    
        } else {    
            double ideal = (double)pll_out * 256.0 / f_i;    
            dq8 = (uint64_t)ideal;    
            double rem = ideal - (double)dq8;    
            st = 0;    
            if (rem >= 1.0 - 1e-9) { dq8 += 1; st = 0; }    
            else if (rem > 0.0) {    
                st = (uint32_t)(rem * 4294967296.0 + 0.5);    
                if (st == 0u) st = 1u;    
            }    
            if (st < snap_lim) st = 0;                    // snap, как в солвере    
            else if (st > (0xFFFFFFFFu - snap_lim)) { dq8 += 1; st = 0; }    
        }    
        if (dq8 < 256 || dq8 > 0xFFFFFFULL) return false;    
        if ((dq8 & 0xFFu) && dq8 < 512) return false;   // дробь при int<2    
        uint32_t d_min = (uint32_t)(DDS_PLL_OUT_MAX / (uint64_t)(f_i + 0.5));      
        if (d_min > 16) d_min = 16;      
        if (d_min > 2)  d_min -= 1;      
        if (d_min < 2)  d_min = 2;      
        if (dq8 < d_min * 256u) return false;           // D<D_min — как в солвере      
        dds_tone_div_q8[i] = (uint32_t)dq8;  
        dds_tone_step[i]   = st;  
        dds_tone_hz[i]     = (double)pll_out * 256.0 /  
                             ((double)dq8 + (double)st / 4294967296.0);  
  
        // Размах дизера: сдвиг мгновенной частоты на 1 LSB frac делителя.  
        // swing ~ f/(256*D); MASH даёт коррекцию -1..+2 -> полка ~±2*swing.  
        double D = (double)dq8 / 256.0 + (double)st / (256.0 * 4294967296.0);  
        double swing = (D > 0.0)  
            ? (double)pll_out / (2.0 * D) -  
              (double)pll_out / (2.0 * (D + 1.0 / 256.0))  
            : 0.0;  
  
        Serial.printf("[1T] tone%u: f=%lu div_q8=%lu step=%lu f_act=%lu swing=%lu Hz/frac\n",  
                      (unsigned)i,  
                      (unsigned long)(f_i + 0.5),  
                      (unsigned long)dq8, (unsigned long)st,  
                      (unsigned long)(dds_tone_hz[i] + 0.5),  
                      (unsigned long)(swing + 0.5));  
    }  
    dds_ntones = ntones;  
  
    // Применяем раскладку с параметрами тона 0  
    DdsPllConfig p0 = plan.pll;  
    p0.gpout_div_q8 = dds_tone_div_q8[0];  
    p0.dither_step  = dds_tone_step[0];  
    return vfo_1tone_tune_raw(DDS_GPOUT_PIN, &p0);  
}  
    
static bool dds_eng_start(void) {    
    if (!vfo_1tone_running()) return false;    
    vfo_1tone_key(true);          // несущая уже настроена в prepare_grid    
    return true;    
}    
  
static void dds_eng_stop(void) {  
    vfo_1tone_key(false);         // gpout off, раскладка pll_usb сохраняется  
}  
  
static bool dds_eng_set_tone(uint8_t idx) {  
    if (!vfo_1tone_running() || idx >= dds_ntones) return false;  
    dds_target_div_q8 = dds_tone_div_q8[idx];  
    dds_target_step   = dds_tone_step[idx];  
    // dds_dither_reset НЕ трогаем: накопители живут между тонами —  
    // фазово-непрерывный FSK, без щелчка на фронте.  
    dds_tone_changed  = true;  
    return true;  
}  
  
static void dds_eng_poll(void) { /* дизер крутится в vfo_1tone_poll() на Core 1 */ }  
  
static bool dds_eng_is_ready(void) { return vfo_1tone_inited(); }  
  
static uint64_t dds_eng_actual_mHz(void) {  
    if (dds_ntones > 0)  
        return (uint64_t)(dds_tone_hz[0] * 1000.0);  
    return (uint64_t)(vfo_1tone_carrier_hz() * 1000.0);  
}  
  
static const VfoEngine s_dds_engine = {  
    dds_eng_init, dds_eng_prepare_grid, dds_eng_start, dds_eng_stop,  
    dds_eng_set_tone, dds_eng_poll, dds_eng_is_ready, dds_eng_actual_mHz  
};  
  
const VfoEngine* vfo_engine_dds(void) { return &s_dds_engine; }

