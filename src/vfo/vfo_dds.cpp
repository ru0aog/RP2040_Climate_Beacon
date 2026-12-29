/**  
 * ============================================================================  
 *  src/vfo/vfo_dds.cpp — DDS-тонгенератор на PLL_USB + CLOCK_GPOUT  
 *  
 *  Отличия от vfo_gpout:      
 *   - pll_sys разгоняется до 192 МГц ПОСТОЯННО (vsel=1.15 В):      
 *     vfo_dds_enter() вызывается один раз из setup() ДО TinyUSB —      
 *     clk_usb пересаживается на pll_sys/4 до старта стека, отвала нет;      
 *     дизер на Core 1 работает быстрее, спуры отодвинуты дальше;      
 *   - калибровка XOSC: calibrated_xosc_hz() = 12 МГц × (1 + XOSC_PPB·1e-9),  
 *     ppb из SET.TXT [XOSC_PPB]; 0 = коррекция выключена;
 *   - одна несущая: tune_raw задаёт div_q8 + шаг дизера;    
 *   - vfo_dds_poll() пишет clk_gpout.div каждую итерацию (MASH-1-1,    
 *     отключаемо через DDS_DITHER_EN);    
 * ============================================================================  
 */  
#include "vfo_dds.h"  
#include "../led.h"                   // led_set() — маркеры отладки  
#include "../trx/core_sync.h"         // core_sync_park_core1/unpark_core1 
#include "../storage/config_parser.h" // HwConfig, hw_cfg — pin_freq_out
#include "../watchdog.h"              // wd_report — солвер дольше 2 с 
#include "vfo_iface.h"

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

#define DDS_GRID_TIMING 0

// ----------------------------------------------------------------------------  
// Константы доменов  
// ----------------------------------------------------------------------------  

// Единственное определение в прошивке (extern в vfo_dds.h / config.h)
// Коррекция кварца из SET.TXT: [XOSC_PPB] — отклонение в ppb    
// (положительное = кварц быстрее номинала). 0 = коррекция выключена.    
double calibrated_xosc_hz(void) {    
    return 12000000.0 * (1.0 + (double)hw_cfg.xosc_corr_ppb * 1e-9);  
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
static volatile uint32_t dds_tone_seq      = 0;    // монотонный счётчик смены тона (Core0++ -> Core1)
static volatile uint32_t dds_tone_ack      = 0;    // подтверждение загрузки Core1
static volatile bool     dds_dither_reset  = false;  // только при tune_raw
static volatile bool     dds_narrowband_mode = false;
volatile bool            dds_cw_mode       = false;

static inline bool dds_is_simple_frac(uint8_t frac) {
    return (frac == 0u   || frac == 128u ||
            frac == 64u  || frac == 192u ||
            frac == 32u  || frac == 96u  || frac == 160u || frac == 224u ||
            frac == 85u  || frac == 171u ||
            frac == 51u  || frac == 102u || frac == 154u || frac == 205u);
}

// Сетка тонов FSK: общий pll_out, у каждого тона свой div_q8 + step
// Переключение — через dds_target_* без сброса накопителей (фаза непрерывна)
#define DDS_MAX_TONES  180  // до 180 тонов (MFSK/IFKP — 33, SSTV — 177)
static uint8_t  dds_ntones = 0;
static uint32_t dds_tone_div_q8[DDS_MAX_TONES];
static uint32_t dds_tone_step[DDS_MAX_TONES];
static double   dds_tone_hz[DDS_MAX_TONES];
// Кольцевой кэш сеток: несколько RSID/MFSK-задач и CW-сетки в ротации    
// не затирают друг друга. Вытеснение — round-robin; 14 слотов хватает    
// на типовое расписание с запасом. RAM: 14 x ~420 байт ~= 5.9 КБ.    
#define DDS_GRID_CACHE_SLOTS  14
typedef struct {  
    bool     valid;  
    bool     snap_on;
    uint16_t snap_range;
    uint64_t base_mHz, step_mHz, xosc;  
    int32_t  xosc_ppb;  
    uint8_t  ntones;  
    DdsPlan  plan;  
    uint64_t pll_out;  
    uint32_t worst;  
    uint32_t div[DDS_MAX_TONES];  
    uint32_t step[DDS_MAX_TONES];  
} DdsGridCacheSlot;  
static DdsGridCacheSlot dds_grid_cache[DDS_GRID_CACHE_SLOTS];  
static uint8_t          dds_grid_cache_head = 0;   // слот для следующей записи

// Число опорных точек minimax: 32 = полный поиск (2*ntones, как до  
// оптимизации), 16/8 — скоростные режимы ценой worst_step.  
// Default 32: качество сетки важнее скорости холодного расчёта;  
// повторные TX всё равно идут через кэш мгновенно.  
#ifndef DDS_GRID_ANCHORS
#define DDS_GRID_ANCHORS 32  
#endif

// Граница ошибки fa_approx в гибридном скоринге, Гц.  
// |fa_approx - fa| < 260 (усечение <<8 + занижение den>>8); 512 — с запасом.  
#define FA_APPROX_BOUND  512ULL  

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
  
// Публичная проверка: пин способен выводить clk_gpout.    
// Дублирует список dds_clk_for_pin — держать синхронно.    
bool vfo_dds_pin_valid(uint8_t pin) {    
    return (pin == 21 || pin == 23 || pin == 24 || pin == 25);    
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
  
bool vfo_dds_enter(void) {    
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

// Точное деление (N << 32) / den с округлением, без 128-бит и double.  
// N = pll_out*256 <= ~2^39, den = dq8*2^32+st <= 2^56, частное < 2^32.  
// 32 итерации long division: rem < den <= 2^56, rem<<1 <= 2^57 — в uint64.  
static uint64_t dds_div_q32_round(uint64_t N, uint64_t den) {  
    uint64_t rem = N, q = 0;  
    for (int i = 31; i >= 0; i--) {  
        rem <<= 1;  
        if (rem >= den) { rem -= den; q |= (1ULL << i); }  
    }  
    if (rem >= den - rem) q += 1;   // round-half-up: 2*rem >= den  
    return q;  
}
// Fixed-point версия: та же логика, но ideal/rem/step/fa в uint64.  
// N = pll_out*256; ideal = N/f = q + r/f; rem = (N - dq8*f)/f.  
// st = round(rem*2^32) = (diff*2^32 + f/2)/f, diff < f <= 255e6 ->  
// diff*2^32 <= 1.1e18, переполнения нет.  
// fa = round(pll_out*256*2^32 / den), den = dq8*2^32+st (<=2^56):    
// точное поразрядное деление dds_div_q32_round — 32 итерации,    
// без 128-битной арифметики и без double.
DdsPlan vfo_dds_find_nearest(uint32_t freq_hz) {  
    DdsPlan best; memset(&best, 0, sizeof(best));  
    DdsPlan best_clean; memset(&best_clean, 0, sizeof(best_clean));  
    best.err_hz = INT32_MAX; best_clean.err_hz = INT32_MAX;  
    uint64_t best_score = UINT64_MAX;  
    uint64_t best_clean_score = UINT64_MAX;  
  
    uint64_t xosc = calibrated_xosc_hz();  
    uint64_t f = freq_hz;  
  
    for (uint32_t refdiv = 1; refdiv <= 63; refdiv++) {  
        wd_report(WD_CH_MAIN_LOOP);  
        uint64_t ref_hz = xosc / refdiv;  
        if (ref_hz < 1000000u) break;  
        for (uint32_t p1 = 1; p1 <= 7; p1++) {  
            for (uint32_t p2 = 1; p2 <= p1; p2++) {  
                uint32_t pd = p1 * p2;  
                uint64_t fb_lo = (DDS_VCO_MIN_HZ + ref_hz - 1) / ref_hz;  
                uint64_t fb_hi = DDS_VCO_MAX_HZ / ref_hz;  
                uint64_t fb_need = (f * pd + ref_hz - 1) / ref_hz;  
                if (fb_need > fb_lo) fb_lo = fb_need;  
                if (fb_hi > 320) fb_hi = 320;  
                if (fb_lo < 16) fb_lo = 16;  
                if (fb_lo > fb_hi) continue;  

                for (uint32_t fb = (uint32_t)fb_lo; fb <= (uint32_t)fb_hi; fb++) {
                    if ((fb & 0x3Fu) == 0u) watchdog_update();
                    uint64_t pll_out = (xosc * fb) /
                                       ((uint64_t)refdiv * pd);
                    if (pll_out > DDS_PLL_OUT_MAX) continue;

                    uint64_t N  = pll_out * 256ULL;      // числитель ideal  
                    uint64_t fl = N / f;  
                    uint64_t cand[4] = { fl, fl + 1,  
                                         fl & ~0xFFULL,  
                                         (fl & ~0xFFULL) + 256 };  
                    for (int c = 0; c < 4; c++) {  
                        uint64_t dq8 = cand[c];  
                        if (dq8 < 256 || dq8 > 0xFFFFFFULL) continue;  
                        if ((dq8 & 0xFFu) && dq8 < 512) continue;  
                        uint32_t d_min = (uint32_t)(DDS_PLL_OUT_MAX / f);  
                        if (d_min > 16) d_min = 16;  
                        if (d_min > 2)  d_min -= 1;  
                        if (d_min < 2)  d_min = 2;  
                        if (dq8 < d_min * 256u) continue;  
  
                        // rem = (N - dq8*f)/f — знаковый остаток в долях f  
                        int64_t diff = (int64_t)N - (int64_t)(dq8 * f);  
                        uint32_t st = 0;  
                        if (diff >= (int64_t)f) {              // rem ~ 1  
                            dq8 += 1;  
                            if (dq8 > 0xFFFFFFULL) continue;  
                            if ((dq8 & 0xFFu) && dq8 < 512) continue;  
                            st = 0;  
                        } else if (diff > 0) {  
                            st = (uint32_t)((((uint64_t)diff << 32) + f / 2) / f);  
                            if (st == 0u) st = 1u;
                        }
                        if (st < (1u << 26)) st = 0;
                        else if (st > (0xFFFFFFFFu - (1u << 26))) {
                            dq8 += 1;
                            if (dq8 > 0xFFFFFFULL) continue;
                            if ((dq8 & 0xFFu) && dq8 < 512) continue;
                            st = 0;
                        }

                        // MASH при dq8=512 (int=2, frac=0): отрицательная
                        // коррекция упрётся в клэмп div<512 в vfo_dds_poll
                        // и исказит последовательность делителей.
                        // Дизеру нужен запас frac — кандидат отбрасываем.
                        if (st != 0 && dq8 <= 512) continue;
#if !DDS_DITHER_EN
                        st = 0;
#endif
                        // Гибридный fa: дешёвая оценка для всех кандидатов,  
                        // точное деление — только для претендентов на best.  
                        // fa_approx = ((N<<24)/(den>>8))<<8; ошибка < 260 Гц  
                        // (усечение частного <=256 + занижение den <0.1).  
                        // E=512 с запасом: кандидат может улучшить best  
                        // только если score_approx < best_*_score + E.  
                        uint64_t den  = (dq8 << 32) | st;      // <= 2^56    
                        uint64_t den8 = den >> 8;    
                        // (N<<24)/(den>>8) = N*2^32/den = fa — сдвиги    
                        // компенсируют друг друга, <<8 НЕ нужен.    
                        // Ошибка: den8 <= den/256 -> оценка завышена на    
                        // fa*256/den < 1 Гц + усечение <1 -> |err| < 2.    
                        uint64_t fa_approx = (N << 24) / den8;
                        int64_t err_a = (int64_t)fa_approx - (int64_t)f;  
                        uint64_t aerr_a = (err_a < 0) ? (uint64_t)(-err_a)  
                                                      : (uint64_t)err_a;  
                        uint8_t frac = (uint8_t)(dq8 & 0xFFu);
                        bool clean = (frac == 0u);  
                        bool bad_frac = (st != 0u) && dds_is_simple_frac(frac);
                        // Предпочитаем высокий pll_out (до 750 МГц) для мелкого шага swing
                        uint64_t pll_pen = (pll_out < DDS_PLL_OUT_MAX)
                                           ? ((DDS_PLL_OUT_MAX - pll_out) >> 14) : 0ULL;

                                           
                        if (aerr_a > 20000 + FA_APPROX_BOUND) continue;  
                        uint64_t step_dist = (st < (0xFFFFFFFFu - st))  
                                             ? st : (0xFFFFFFFFu - st);  
                        // Минимизируем step_dist (на УКВ >50 МГц с 4x весом, чтобы
                        // делитель стоял статично >99.5% тактов и не поднимал полку)
                        uint64_t step_term = (f <= 50000000ULL)
                                             ? (step_dist >> 14)
                                             : (step_dist >> 12);
                        uint64_t score_a = aerr_a + step_term + pll_pen;  
                        if (clean && st != 0) score_a += (1ULL << 32);  
                        else if (bad_frac)    score_a += (1ULL << 26);  

  
                        bool contender =  
                            (score_a < best_score ||  
                             score_a - best_score < FA_APPROX_BOUND) ||  
                            (clean &&  
                             (score_a < best_clean_score ||  
                              score_a - best_clean_score < FA_APPROX_BOUND)) ||  
                            (clean && st == 0);   // точный err нужен для early-exit  
                        if (!contender) continue;
  
                        // Точное fa — только для претендентов.  
                        uint64_t fa   = dds_div_q32_round(N, den);  
                        int64_t err = (int64_t)fa - (int64_t)f;  
                        uint64_t aerr = (err < 0) ? (uint64_t)(-err) : (uint64_t)err;  
  
                        if (aerr > 20000) continue;  
                        uint64_t score = aerr + step_term + pll_pen;  

                        if (clean && st != 0) score += (1ULL << 32);  
                        else if (bad_frac)    score += (1ULL << 26);  
  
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
    }  
  
    int64_t max_clean_err = hw_cfg.pdds_clean_snap ? (int64_t)hw_cfg.pdds_snap_range_hz : -1;
    if (best_clean.valid && best_clean.pll.dither_step == 0 &&  
        llabs(best_clean.err_hz) <= max_clean_err)  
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
    if (!dds_inited) return false;   // enter — только из setup(), до TinyUSB  
  
    uint32_t out_hz = 0;  
    if (!dds_set_pll_usb(pll, &out_hz)) return false;  
  
    dds_pll_out_hz = out_hz;        
    dds_pin = pin;        
    // f_act с дизером: pll_out/(div_q8 + step/2^32) — совпадает с plan.f_act      
    dds_carrier_hz = (double)out_hz * 256.0 /      
                     ((double)pll->gpout_div_q8 + (double)pll->dither_step / 4294967296.0);           
    
    // Прямая настройка clk_gpoutN без clock_configure():
    // исключает цикл «выкл -> глитч AUXSRC -> вкл» и преждевременный вывод на GP21
    gpio_set_function(pin, GPIO_FUNC_SIO);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, 0);
    hw_clear_bits(&clocks_hw->clk[dds_clk_idx].ctrl, CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS);
    hw_write_masked(&clocks_hw->clk[dds_clk_idx].ctrl,
                    CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB << CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_LSB,
                    CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_BITS);
    clocks_hw->clk[dds_clk_idx].div = pll->gpout_div_q8;
    
    dds_target_div_q8 = pll->gpout_div_q8;      
#if DDS_DITHER_EN    
    dds_target_step   = pll->dither_step;   // дизер из солвера    
#else    
    dds_target_step   = 0;                  // обходочка: статичный делитель    
#endif    
    dds_dither_reset  = true;               // накопитель с нуля на новой раскладке      
    __dmb();
    uint32_t req_seq = dds_tone_seq + 1u;
    dds_tone_seq     = req_seq;

    dds_running = true;  
    // Ждём подтверждения загрузки нового делителя от Core 1 (до 2 мс)
    uint32_t t_sync = time_us_32();
    while (dds_tone_ack != req_seq && (uint32_t)(time_us_32() - t_sync) < 2000u) {
        tight_loop_contents();
    }

    Serial.printf("[1T] pin=%u pll_out=%lu div_q8=%lu (%lu.%03lu) step=%lu %s\n",  
                (unsigned)pin, (unsigned long)out_hz,  
                (unsigned long)pll->gpout_div_q8,  
                (unsigned long)(pll->gpout_div_q8 >> 8),  
                (unsigned long)(((pll->gpout_div_q8 & 0xFF) * 1000) / 256),  
                (unsigned long)pll->dither_step,  
                (pll->dither_step == 0) ? "STATIC" : "DITHER");  
    
    vfo_dds_key(false);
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
void __not_in_flash_func(vfo_dds_poll)(void) {    
    if (!dds_running) return;    
    
    static uint32_t l_div_q8     = 256;    
    static uint32_t l_step       = 0;    
    static uint32_t l_acc1       = 0;    
    static uint32_t l_acc2       = 0;    
    static uint32_t l_carry2_prv = 0;    
    static uint32_t l_seq        = 0;    
    static uint32_t last_us      = 0;    
    static volatile uint32_t* div_reg = nullptr;    
    
    uint32_t cur_seq = dds_tone_seq;
    bool switched = false;
    if (__builtin_expect(div_reg == nullptr || cur_seq != l_seq, 0)) {      
        do {
            cur_seq  = dds_tone_seq;
            __dmb();
            div_reg  = &clocks_hw->clk[dds_clk_idx].div;      
            l_div_q8 = dds_target_div_q8;      
            l_step   = dds_target_step;      
            if (dds_dither_reset) {
                l_acc1 = 0; l_acc2 = 0; l_carry2_prv = 0;    
                dds_dither_reset = false;    
            }    
            __dmb();
        } while (dds_tone_seq != cur_seq); // перечитываем, если Core 0 обновил тон в середине чтения
        l_seq = cur_seq;
        dds_tone_ack = cur_seq;
        switched = true;
    }    
    
    volatile uint32_t* reg = div_reg;
    uint32_t base_div = l_div_q8;
    uint32_t step     = l_step;

    if (!step) {                      // CLEAN-тон: делитель статичен    
        *reg = base_div;    
        return;    
    }    

    // 1 шаг MASH-1-1 2-го порядка за период обновления (без потери переносов)
    uint32_t c1 = __builtin_add_overflow(l_acc1, step, &l_acc1) ? 1u : 0u;
    uint32_t c2 = __builtin_add_overflow(l_acc2, l_acc1, &l_acc2) ? 1u : 0u;
    int32_t corr = (int32_t)c1 + (int32_t)c2 - (int32_t)l_carry2_prv;
    l_carry2_prv = c2;

    int32_t div = (int32_t)base_div + corr;
    if (div < 512) div = 512;
    else if (div > 0xFFFFFF) div = 0xFFFFFF;
    *reg = (uint32_t)div;

}    

  
// Ключевание: enable/disable clk_gpout. При key-off пин уходит в Hi-Z    
// (SIO input) + внутренний pull-down — в паузах на выходе 0 В, а не    
// последний уровень меандра. При key-on — обратно на GPCK.    
void vfo_dds_key(bool on) {    
    if (!dds_running) return;    
    if (on) {    
        hw_set_bits(&clocks_hw->clk[dds_clk_idx].ctrl, CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS);    
        busy_wait_us(150);                              // прогрев делителя и MASH до подключения пина    
        gpio_disable_pulls(dds_pin);                    // снять pull-down на время TX    
        gpio_set_function(dds_pin, GPIO_FUNC_GPCK);     // подключаем пин к уже стабильному такту    
    } else {    
        gpio_set_function(dds_pin, GPIO_FUNC_SIO);      // сначала отключаем пин от такта    
        gpio_set_dir(dds_pin, GPIO_OUT);    
        gpio_put(dds_pin, 0);    
        hw_clear_bits(&clocks_hw->clk[dds_clk_idx].ctrl, CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS);    
    }    
    dds_key_on = on;    
}

  
// ----------------------------------------------------------------------------  
// DDSOFF — полный выход: gpout off, домены на pll_usb 48 МГц,  
// pll_sys -> 133 МГц, vsel -> дефолт  
// ----------------------------------------------------------------------------  
  
void vfo_dds_exit(void) {    
    // Гасим несущую и прижимаем пин к жёсткому нулю    
    if (dds_running) {      
        vfo_dds_key(false);      
        gpio_set_function(dds_pin, GPIO_FUNC_SIO);      
        gpio_set_dir(dds_pin, GPIO_OUT);      
        gpio_put(dds_pin, 0);                           // жёсткий ноль после TX    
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

void vfo_dds_release(void) {      
    if (!dds_running) return;      
    hw_clear_bits(&clocks_hw->clk[dds_clk_idx].ctrl, CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS);      
    gpio_set_function(dds_pin, GPIO_FUNC_SIO);    
    gpio_set_dir(dds_pin, GPIO_OUT);    
    gpio_put(dds_pin, 0);                               // жёсткий ноль    
    dds_running = false;      
}

void vfo_dds_set_narrowband(bool on) {
    dds_narrowband_mode = on;
}

void vfo_dds_init_lite(void) {    
    dds_inited = true;   // backend доступен; pll_sys остаётся как есть (192 МГц)    
}  

double vfo_dds_carrier_hz(void) { return dds_carrier_hz; }    
bool   vfo_dds_running(void)    { return dds_running; }    
bool   vfo_dds_inited(void)     { return dds_inited; }  
  
// ============================================================================  
// VfoEngine-обёртка: бэкенд DDS для vfo.cpp (RTTY/CW идут через vfo_tone())  
// ============================================================================  
  
static bool dds_eng_init(void) {  
    // enter уже выполнен из setup() до TinyUSB; здесь только проверка  
    return vfo_dds_inited();  
}  
  
static bool dds_eng_prepare_grid(uint64_t base_mHz, uint64_t step_mHz, uint8_t ntones,  
                                 bool allow_snap) {
    if (ntones == 0 || ntones > DDS_MAX_TONES) return false;  
    bool do_snap = allow_snap && hw_cfg.pdds_clean_snap;
    uint16_t snap_rng = hw_cfg.pdds_snap_range_hz;
    // Для одиночного тона CW с включённым PDDS_CLEAN_SNAP притягиваемся к чистому узлу в пределах ±PDDS_SNAP_RANGE
    if (do_snap && ntones == 1) {
        uint32_t f_hz = (uint32_t)((base_mHz + 500ULL) / 1000ULL);
        DdsPlan cp = vfo_dds_find_nearest(f_hz);
        if (cp.valid && cp.clean && cp.pll.dither_step == 0 &&
            llabs(cp.err_hz) <= (int64_t)snap_rng) {
            dds_tone_div_q8[0] = cp.pll.gpout_div_q8;
            dds_tone_step[0]   = 0;
            dds_tone_hz[0]     = (double)cp.f_act_hz;
            dds_ntones         = 1;
            Serial.printf("[1T] clean-snap: target=%lu actual=%lu err=%+ld Hz\n",
                          (unsigned long)f_hz, (unsigned long)cp.f_act_hz, (long)cp.err_hz);
            return vfo_dds_tune_raw((uint8_t)hw_cfg.pin_freq_out, &cp.pll);
        }
    }

    uint32_t base_hz = (uint32_t)(base_mHz / 1000ULL);
    uint64_t xosc = (uint64_t)calibrated_xosc_hz();
#if DDS_GRID_TIMING
    uint32_t grid_t0 = time_us_32();
#endif
    // Повторная задача: ищем готовую сетку в кольцевом кэше    
    // (все сетки, включая однотоновые).    
    int cache_hit = -1;    
    for (uint8_t s = 0; s < DDS_GRID_CACHE_SLOTS; ++s) {    
        const DdsGridCacheSlot* sl = &dds_grid_cache[s];    
        if (sl->valid &&    
            sl->snap_on == do_snap &&
            sl->snap_range == snap_rng &&
            sl->base_mHz == base_mHz &&    
            sl->step_mHz == step_mHz &&    
            sl->ntones == ntones &&    
            sl->xosc == xosc &&    
            sl->xosc_ppb == hw_cfg.xosc_corr_ppb) {    
            cache_hit = s;    
            break;    
        }    
    }
    if (cache_hit >= 0) {  
        const DdsGridCacheSlot* sl = &dds_grid_cache[cache_hit];  
        for (uint8_t i = 0; i < ntones; ++i) {  
            dds_tone_div_q8[i] = sl->div[i];  
            dds_tone_step[i] = sl->step[i];  
            dds_tone_hz[i] = (double)sl->pll_out * 256.0 /  
                ((double)dds_tone_div_q8[i] +  
                 (double)dds_tone_step[i] / 4294967296.0);  
        }  
        dds_ntones = ntones;  
        Serial.printf("[1T] grid: base=%lu Hz pll_out=%lu worst_step=%lu\n",  
                      (unsigned long)base_hz,  
                      (unsigned long)sl->pll_out,  
                      (unsigned long)sl->worst);  
        for (uint8_t i = 0; i < ntones; ++i) {  
            double f_i = (double)(base_mHz + (uint64_t)i * step_mHz) / 1000.0;  
            double D = (double)dds_tone_div_q8[i] / 256.0 +  
                (double)dds_tone_step[i] / (256.0 * 4294967296.0);  
            double swing = (D > 0.0)  
                ? (double)sl->pll_out / D -  
                  (double)sl->pll_out / (D + 1.0 / 256.0)  
                : 0.0;  
            Serial.printf("[1T] tone%u: f=%lu div_q8=%lu step=%lu f_act=%lu swing=%lu Hz/frac\n",  
                          (unsigned)i, (unsigned long)(f_i + 0.5),  
                          (unsigned long)dds_tone_div_q8[i],  
                          (unsigned long)dds_tone_step[i],  
                          (unsigned long)(dds_tone_hz[i] + 0.5),  
                          (unsigned long)(swing + 0.5));  
        }  
#if DDS_GRID_TIMING  
        Serial.printf("[1T] grid_time_us=%lu cache=%d\n",  
                      (unsigned long)(time_us_32() - grid_t0), cache_hit);  
#endif  
        DdsPllConfig p0 = sl->plan.pll;  
        p0.gpout_div_q8 = dds_tone_div_q8[0];  
        p0.dither_step = dds_tone_step[0];  
        return vfo_dds_tune_raw((uint8_t)hw_cfg.pin_freq_out, &p0);  
    }
    // Minimax по опорным точкам: find_nearest от каждого тона сетки,  
    // для каждого кандидата pll_out считаем step всех тонов и берём  
    // pll_out, где ХУДШИЙ step_dist минимален — все тона дизерят  
    // умеренно вместо одного чистого и одного шумного (step~0.97).  
    DdsPlan   plan; memset(&plan, 0, sizeof(plan));  
    uint64_t  pll_out = 0;  
    uint32_t  best_worst = 0xFFFFFFFFu;  
  
    // Опорные точки с шагом step/2: тоны сетки + середины между ними —  
    // больше кандидатов pll_out, выше шанс малого worst_step.  
    // DDS_GRID_ANCHORS: 32 = все якоря (полный поиск), меньше —  
    // равномерная выборка по интервалу (скоростной режим).  
    const uint8_t total_anchors = (uint8_t)(2u * ntones);  
    const uint8_t nanchors = (total_anchors < DDS_GRID_ANCHORS)  
                                 ? total_anchors : DDS_GRID_ANCHORS;  
    uint64_t seen_out[DDS_GRID_ANCHORS];  
    uint8_t seen_count = 0;  
    for (uint8_t k = 0; k < nanchors; k++) {  
        watchdog_update();  
        // При nanchors == total_anchors — все якоря подряд; иначе  
        // равномерно покрываем весь интервал крайних тонов и середин.  
        uint8_t a = (nanchors == total_anchors) ? k :  
            (uint8_t)(((uint16_t)k * (total_anchors - 1u)) / (nanchors - 1u));
        uint32_t anchor_hz = (uint32_t)((base_mHz + step_mHz * a / 2) / 1000ULL);
        DdsPlan cand = vfo_dds_find_nearest(anchor_hz);
        if (!cand.valid) continue;

        // Та же формула, что в dds_set_pll_usb: умножение ДО деления.  
        // (xosc/refdiv)*fbdiv усекает дробь до умножения — pll_out  
        // расходится с реальным на десятки Гц, и таблица step  
        // перестаёт соответствовать железу.  
        uint64_t c_out = (xosc * cand.pll.fbdiv) /  
                         ((uint64_t)cand.pll.refdiv * cand.pll.p1 * cand.pll.p2);  
        if (c_out == 0) continue;
        bool duplicate = false;
        for (uint8_t j = 0; j < seen_count; ++j) {
            if (seen_out[j] == c_out) { duplicate = true; break; }
        }
        if (duplicate) continue;
        if (seen_count < DDS_GRID_ANCHORS) seen_out[seen_count++] = c_out;
  
        // Худший step_dist по всем тонам при этом pll_out.  
        // Snap применяем ТО ЖЕ, что в таблице ниже — иначе worst_step  
        // не соответствует реально записанным step.  
        uint32_t worst = 0;    
        bool cand_ok = true;
        bool pruned = false;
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
                            (f_i * f_i) * 4294967296.0;   // Q8 -> единицы step (2^32)
                uint32_t lm = (uint32_t)(ds / 4.0);  
                if (lm < c_snap) c_snap = lm;  
                if (c_snap < (1u << 20)) c_snap = (1u << 20);  
            }  


            if (st < c_snap) st = 0;  
            else if (st > (0xFFFFFFFFu - c_snap)) { dq8 += 1; st = 0; }
            if (dq8 < 256 || dq8 > 0xFFFFFFULL) { cand_ok = false; break; }
            if ((dq8 & 0xFFu) && dq8 < 512) { cand_ok = false; break; }
            if (st != 0 && dq8 <= 512) { cand_ok = false; break; }  // MASH-клэмп
            // Тот же адаптивный гейт D_min, что в find_nearest —    
            // иначе minimax отбросит кандидата, которого солвер принял.    
            uint32_t d_min = (uint32_t)(DDS_PLL_OUT_MAX / (uint64_t)(f_i + 0.5));      
            if (d_min > 16) d_min = 16;      
            if (d_min > 2)  d_min -= 1;      
            if (d_min < 2)  d_min = 2;      
            if (dq8 < d_min * 256u) { cand_ok = false; break; }      
            uint32_t dist = (st < (0xFFFFFFFFu - st)) ? st : (0xFFFFFFFFu - st);    
            // Не допускаем пересечения целочисленного узла div (dq8 % 256 == 0) внутри многотоновой сетки
            if ((dq8 & 0xFFu) == 0u && dist < 0x80000000u) dist += 0x40000000u;
            if (dist > worst) worst = dist;
            if (worst >= best_worst) { pruned = true; break; }

        }
        if (!cand_ok || pruned) continue;
        if (worst < best_worst) {
            best_worst = worst;
            plan = cand;
            pll_out = c_out;
            if (best_worst == 0) break;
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
                       (f_base_d * f_base_d) * 4294967296.0;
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
        if (st != 0 && dq8 <= 512) return false;        // MASH-клэмп в poll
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
            ? (double)pll_out / D -
              (double)pll_out / (D + 1.0 / 256.0)
            : 0.0;
  
        Serial.printf("[1T] tone%u: f=%lu div_q8=%lu step=%lu f_act=%lu swing=%lu Hz/frac\n",  
                      (unsigned)i,  
                      (unsigned long)(f_i + 0.5),  
                      (unsigned long)dq8, (unsigned long)st,  
                      (unsigned long)(dds_tone_hz[i] + 0.5),  
                      (unsigned long)(swing + 0.5));  
    }  
    dds_ntones = ntones;    
    {
        DdsGridCacheSlot* sl = &dds_grid_cache[dds_grid_cache_head];
        dds_grid_cache_head = (dds_grid_cache_head + 1u) % DDS_GRID_CACHE_SLOTS;
        sl->valid = true;
        sl->snap_on = do_snap;
        sl->snap_range = snap_rng;
        sl->base_mHz = base_mHz;
        sl->step_mHz = step_mHz;
        sl->ntones = ntones;
        sl->xosc = xosc;
        sl->xosc_ppb = hw_cfg.xosc_corr_ppb;
        sl->plan = plan;
        sl->pll_out = pll_out;
        sl->worst = best_worst;
        for (uint8_t i = 0; i < ntones; ++i) {
            sl->div[i] = dds_tone_div_q8[i];
            sl->step[i] = dds_tone_step[i];
        }
    }
#if DDS_GRID_TIMING  
    Serial.printf("[1T] grid_time_us=%lu cache=0 anchors=%u\n",  
                  (unsigned long)(time_us_32() - grid_t0),  
                  (unsigned)nanchors);  
#endif
  
    // Применяем раскладку с параметрами тона 0 на пин из SET.TXT    
    // (21/23/24/25 — класс проверен при выборе топологии в setup())    
    DdsPllConfig p0 = plan.pll;    
    p0.gpout_div_q8 = dds_tone_div_q8[0];    
    p0.dither_step  = dds_tone_step[0];    
    return vfo_dds_tune_raw((uint8_t)hw_cfg.pin_freq_out, &p0); 
}  
    
static bool dds_eng_start(void) {    
    if (!vfo_dds_running()) return false;    
    vfo_dds_key(true);          // несущая уже настроена в prepare_grid    
    return true;    
}    
  
static void dds_eng_stop(void) {  
    vfo_dds_key(false);         // gpout off, раскладка pll_usb сохраняется  
}  
  
static bool dds_eng_set_tone(uint8_t idx) {  
    if (!vfo_dds_running() || idx >= dds_ntones) return false;  
    dds_target_div_q8 = dds_tone_div_q8[idx];  
    dds_target_step   = dds_tone_step[idx];  
    __dmb();
    dds_tone_seq = dds_tone_seq + 1u;
    return true;  
}
  
static void dds_eng_poll(void) { /* дизер крутится в vfo_dds_poll() на Core 1 */ }  
  
static bool dds_eng_is_ready(void) { return vfo_dds_inited(); }  
  
static uint64_t dds_eng_actual_mHz(void) {  
    if (dds_ntones > 0)  
        return (uint64_t)(dds_tone_hz[0] * 1000.0);  
    return (uint64_t)(vfo_dds_carrier_hz() * 1000.0);  
}  
  
static const VfoEngine s_dds_engine = {  
    dds_eng_init, dds_eng_prepare_grid, dds_eng_start, dds_eng_stop,  
    dds_eng_set_tone, dds_eng_poll, dds_eng_is_ready, dds_eng_actual_mHz  
};  
  
const VfoEngine* vfo_engine_dds(void) { return &s_dds_engine; }

