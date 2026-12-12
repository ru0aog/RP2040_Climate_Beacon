/**  
 * ============================================================================  
 *  vfo_dds.cpp — DDS-тонгенератор на PIO SM + автотюн pll_sys  
 *  Порт vfo_hardware.cpp (RP2040_beacon, RU0AOG) под Climate_Beacon.  
 *  
 *  Принцип: меандр на PIO SM (2-тактовая программа), делитель clkdiv 16.8  
 *  дизерится MASH-1-1 + RPDF/TPDF на Core 1 (тело — vfo_dds_poll(),  
 *  вызывается из loop1). Автотюн перебирает pll_sys (refdiv×fbdiv×p1×p2)  
 *  с метрикой спуров — clk_sys подстраивается под целевую частоту.  
 * ============================================================================  
 */  
  
#include "vfo_dds.h"  
#include "vfo_1tone.h"            // calibrated_xosc_hz()  
#include "../trx/core_sync.h"     // core_sync_park_core1/unpark_core1  
#include "vfo_iface.h"  

#include "pico/stdlib.h"  
#include "hardware/pio.h"  
#include "hardware/clocks.h"  
#include "hardware/pll.h"  
#include "hardware/gpio.h"  
#include "hardware/vreg.h"  
#include "hardware/sync.h"  
#include "hardware/timer.h"  
#include "hardware/structs/pll.h"  
#include "hardware/structs/ssi.h"  
#include <math.h>  
#include <string.h>  
  
// ДИАГНОСТИКА  
#define DDS_PLL_DEBUG   0         // 1 — отладочная печать автотюна/PLL  
  
// ----------------------------------------------------------------------------  
// Лимиты (в референсе — из flash persist_clock_limits; здесь константы)  
// ----------------------------------------------------------------------------  
// DDS_CLK_SYS_MIN/MAX_HZ, DDS_PLL_VCO_MIN/MAX_HZ — в vfo_dds.h    
#define DDS_CLK_SYS_NOMINAL_HZ  133000000ULL   // номинал шины    
  
// ----------------------------------------------------------------------------  
// Константы метрики автотюна (как в референсе)  
// ----------------------------------------------------------------------------  
#define DDS_INT_PENALTY        500000000ULL // жёсткий запрет pio_int < 4  
#define DDS_SPUR_MIN_OFFSET_HZ 1000000ULL   // запретный пояс FRAC8-спура, Гц  
#define DDS_DMIN_CEILING       280000000ULL // гейт близкой гребёнки дизера  
#define DDS_K8_BELT            (1u << 25)   // пояс отсечения у якорей k/8  
#define DDS_SPUR_HORIZON_HZ    3000000ULL   // спур ближе 3 МГц — штраф за уровень  

PllConfig dds_pll_overclock = { 133, 6, 2, 133000000ULL,  
                                (uint32_t)VREG_VOLTAGE_DEFAULT, false, 1 };  

// ----------------------------------------------------------------------------  
// Типы  
// ----------------------------------------------------------------------------  
struct MetricBreakdown {  
    uint32_t raw_step;  
    uint32_t frac;  
    uint32_t ctz_val;  
    uint64_t ctz_penalty;  
    uint64_t center_dist;  
    uint64_t mash_penalty;  
    uint64_t clk_penalty;  
    uint64_t int_penalty;  
    uint64_t spur_power_pen;  
    uint64_t total_metric;  
};  
  
// ----------------------------------------------------------------------------  
// Прототипы внутренних функций  
// ----------------------------------------------------------------------------  
static void __not_in_flash_func(dds_detach_peripheral_clock)(void);  
static void __not_in_flash_func(dds_set_clk_sys)(const PllConfig& cfg, uint32_t vsel);  
static VfoParameters dds_calc_params_mhz(uint64_t clk_sys_hz, uint64_t mhz_target);  
static uint64_t dds_pll_metric_verbose(uint64_t clk_sys_hz, uint64_t target_mhz,  
                                       MetricBreakdown *b, VfoParameters *out);  
static uint64_t dds_pll_metric(uint64_t clk_sys_hz, uint64_t target_mhz,  
                               VfoParameters *out);  
static float    dds_frac_spur_level_db(uint16_t pio_int, uint8_t pio_frac);  
static uint64_t dds_frac_spur_min_off_hz(uint16_t pio_int, uint8_t pio_frac,  
                                         uint64_t clk_sys_hz);  
static void     dds_rebuild_tone_table(uint64_t base_mhz, uint64_t step_mhz);  
static vreg_voltage dds_vsel_for(uint64_t clk_hz);  
  
// ----------------------------------------------------------------------------  
// Состояние  
// ----------------------------------------------------------------------------  
  
// Профили тактирования  
PllConfig dds_pll_nominal = { 133, 6, 2, 133000000ULL,  
                              (uint32_t)VREG_VOLTAGE_DEFAULT, false, 1 };  
  
volatile bool dds_clk_boosted = false;      // разгон активен  
  
// PIO  
static PIO          dds_pio = pio0;    
static int          dds_sm  = -1;   // -1 = не захвачен    
static unsigned int dds_pio_offset = 0;  
static bool         dds_pio_loaded = false;  
int                 dds_pin_freq_out = 19;  // пин меандра PIO-DDS (GP19, отдельно от GP21/clk_gpout)  
  
// Таблица тонов в RAM (горячий доступ из poll)  
VfoParameters __attribute__((section(".time_critical.vfo_tones")))    
    dds_tones[DDS_TONES_COUNT];    
  
static uint8_t          dds_active_tone = DDS_TONE_NONE;  
static volatile bool    dds_tone_changed = false;  
static volatile bool    dds_dither_reset_pending = false;  
  
// Межъядерный спинлок  
static spin_lock_t* dds_spin_lock = nullptr;  
  
// Переменные обмена Core0 -> Core1 (под спинлоком)  
static volatile uint32_t dds_step           = 0;  
static volatile uint32_t dds_target_pio_int  = 8;  
static volatile uint32_t dds_target_pio_frac = 0;  
static volatile uint32_t dds_frac_dither_mask = 0x03u;  
volatile uint8_t dds_narrowband_mode = 0;    // 1 = узкая полоса, дизер off  
  
static volatile bool dds_running = false;    // генерация активна (key_down)  
static volatile bool dds_inited  = false;    // модуль инициализирован  

// ГПСЧ Xorshift32  
#define DDS_RAND_SEED_INIT 0xACE1u  
static volatile uint32_t dds_xorshift_state = DDS_RAND_SEED_INIT;  
  
uint64_t dds_current_clk_sys_hz = 0;   // 0 = не измерен (extern в .h)    
static uint64_t dds_base_mhz = 0;           // базовый тон сетки, мГц  
static uint64_t dds_step_mhz = 0;           // шаг сетки, мГц  
static uint32_t dds_current_freq_hz = 0;    // диагностика  
  
// PIO-программа меандра (2 такта: set pins,1 / set pins,0)  
static const uint16_t dds_pio_square_instr[] = { 0xe001, 0xe000 };  
static const pio_program_t dds_pio_square_program = {  
    .instructions = dds_pio_square_instr,  
    .length = 2,  
    .origin = -1,  
    .pio_version = 0  
};  
  
// ----------------------------------------------------------------------------  
// Утилиты  
// ----------------------------------------------------------------------------  
  
// VREG под частоту шины (как в референсе)  
static vreg_voltage dds_vsel_for(uint64_t clk_hz) {  
    if (clk_hz >= 250000000ULL)      return VREG_VOLTAGE_1_30;  
    else if (clk_hz >= 200000000ULL) return VREG_VOLTAGE_1_25;  
    else if (clk_hz > 133000000ULL)  return VREG_VOLTAGE_1_15;  
    return VREG_VOLTAGE_DEFAULT;  
}  
  
// clk_peri -> pll_usb 48 МГц на время перестройки pll_sys  
static void __not_in_flash_func(dds_detach_peripheral_clock)(void) {  
    clock_configure(clk_peri, 0,  
        CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,  
        48 * 1000000, 48 * 1000000);  
}  
  
// ----------------------------------------------------------------------------  
// Безопасная перестройка pll_sys + vreg (двухранговый сдвиг, BAUDR-fix,  
// LOCK-мониторинг, самопроверка с ре-секвенсом — как в референсе)  
// ----------------------------------------------------------------------------  
static void __not_in_flash_func(dds_set_clk_sys)(const PllConfig& cfg_in,  
                                                 uint32_t vsel) {  
    PllConfig cfg = cfg_in;  
    if (cfg.refdiv == 0) cfg.refdiv = 1;  
  
    // p1=1 недокументированно делит пополам на VCO < ~2.8 ГГц — отклоняем  
    if (cfg.p1 < 2) cfg = dds_pll_nominal;  
  
    uint32_t xosc = (uint32_t)calibrated_xosc_hz();  
    uint32_t target_clk_hz = (uint32_t)(((uint64_t)cfg.fbdiv * xosc) /    
                             (uint64_t)(cfg.refdiv * cfg.p1 * cfg.p2));    
    if (dds_current_clk_sys_hz == 0)    
        dds_current_clk_sys_hz =    
            frequency_count_khz(CLOCKS_FC0_SRC_VALUE_CLK_SYS) * 1000u;    
    bool is_overclocking = (target_clk_hz > dds_current_clk_sys_hz);    
  
    if (is_overclocking) {  
        vreg_set_voltage((vreg_voltage)vsel);  
        busy_wait_us(500);  
    }  
  
    dds_detach_peripheral_clock();  
    uint32_t ints_status = save_and_disable_interrupts();  
  
    // clk_sys -> XOSC (SCK флэша безопасен)  
    clock_configure(clk_sys,  
        CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
        CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,  
        xosc, xosc);  
  
    // Округление ВВЕРХ: pll_init делит целочисленно, иначе fbdiv-1  
    uint64_t ref_hz = ((uint64_t)xosc + cfg.refdiv - 1u) / cfg.refdiv;  
    uint32_t vco_nominal_hz = (uint32_t)(ref_hz * (uint64_t)cfg.fbdiv);  
  
    pll_init(pll_sys, cfg.refdiv, vco_nominal_hz, cfg.p1, cfg.p2);  
  
    uint32_t timeout = 20000;  
    while (!(pll_sys_hw->cs & PLL_CS_LOCK_BITS) && --timeout)  
        tight_loop_contents();  
  
    // BAUDR: SCK флэша строго <= 48 МГц  
    const uint32_t FLASH_SAFE_MAX_HZ = 48000000u;  
    uint32_t ssi_baud = (target_clk_hz + FLASH_SAFE_MAX_HZ - 1) / FLASH_SAFE_MAX_HZ;  
    ssi_baud = (ssi_baud + 1u) & ~1u;  
    if (ssi_baud < 2u)  ssi_baud = 2u;  
    if (ssi_baud > 34u) ssi_baud = 34u;  
    ssi_hw->ssienr = 0;  
    ssi_hw->baudr  = ssi_baud;  
    ssi_hw->ssienr = 1;  
  
    // clk_sys -> PLL_SYS  
    clock_configure(clk_sys,  
        CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
        CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
        target_clk_hz, target_clk_hz);  
  
    restore_interrupts(ints_status);  
  
    // Самопроверка: при промахе — полный ре-секвенс (до 3 попыток)  
    bool locked_ok = false;  
    uint32_t meas_khz = 0;  
    uint32_t expect_khz = cfg.clk_sys_hz / 1000u;  
  
    for (int attempt = 0; attempt < 3; attempt++) {  
        busy_wait_us(300);  
        meas_khz = frequency_count_khz(CLOCKS_FC0_SRC_VALUE_CLK_SYS);  
        if (meas_khz > expect_khz * 997u / 1000u &&  
            meas_khz < expect_khz * 1003u / 1000u) {  
            locked_ok = true;  
            break;  
        }  
        uint32_t ints2 = save_and_disable_interrupts();  
        clock_configure(clk_sys,  
            CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
            CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,  
            xosc, xosc);  
        pll_init(pll_sys, cfg.refdiv, vco_nominal_hz, cfg.p1, cfg.p2);  
        timeout = 20000;  
        while (!(pll_sys_hw->cs & PLL_CS_LOCK_BITS) && --timeout)  
            tight_loop_contents();  
        clock_configure(clk_sys,  
            CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
            CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
            target_clk_hz, target_clk_hz);  
        restore_interrupts(ints2);  
    }  
  
    if (!locked_ok) {  
        // 3 промаха — откат на номинал  
        clock_configure(clk_sys,  
            CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
            CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,  
            xosc, xosc);  
        uint64_t ref_fb = ((uint64_t)xosc + dds_pll_nominal.refdiv - 1u) /  
                          dds_pll_nominal.refdiv;  
        pll_init(pll_sys, dds_pll_nominal.refdiv,  
                 (uint32_t)(ref_fb * (uint64_t)dds_pll_nominal.fbdiv),  
                 dds_pll_nominal.p1, dds_pll_nominal.p2);  
        timeout = 20000;  
        while (!(pll_sys_hw->cs & PLL_CS_LOCK_BITS) && --timeout)  
            tight_loop_contents();  
        clock_configure(clk_sys,    
            CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,    
            CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,    
            dds_pll_nominal.clk_sys_hz, dds_pll_nominal.clk_sys_hz);    
        clock_configure(clk_peri, 0,    
            CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLK_SYS,    
            (uint32_t)dds_pll_nominal.clk_sys_hz,    
            (uint32_t)dds_pll_nominal.clk_sys_hz);    
        dds_current_clk_sys_hz = dds_pll_nominal.clk_sys_hz;      
        return;      
    }  
  
    if (!is_overclocking) {    
        busy_wait_us(100);    
        vreg_set_voltage((vreg_voltage)vsel);    
    }    
    
    // clk_peri обратно на clk_sys — UART/SPI baud считаются от него    
    clock_configure(clk_peri, 0,    
        CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLK_SYS,    
        target_clk_hz, target_clk_hz);    
    
    dds_current_clk_sys_hz = cfg.clk_sys_hz;      
}      
  
// ----------------------------------------------------------------------------  
// Xorshift32  
// ----------------------------------------------------------------------------  
static inline __attribute__((always_inline)) uint32_t  
    __not_in_flash_func(dds_xorshift32)(void) {  
    uint32_t x = dds_xorshift_state;  
    x ^= x << 13;  
    x ^= x >> 17;  
    x ^= x << 5;  
    dds_xorshift_state = x;  
    return x;  
}  
  
// ----------------------------------------------------------------------------  
// Тело дизера — вызывать из loop1() на Core 1 каждый цикл.  
// MASH-1-1 (2-й порядок) + RPDF на шаге + TPDF на фракции.  
// Пишет sm.clkdiv (16.8) каждую итерацию.  
// ----------------------------------------------------------------------------  
void __not_in_flash_func(vfo_dds_poll)(void) {  
    // Локальные резидентные копии параметров тона  
    static int32_t  l_step  = 0;  
    static int32_t  l_int   = 8;  
    static int32_t  l_frac  = 0;  
    static uint32_t l_dmask = 0;  
  
    // Накопители MASH  
    static uint32_t loc_acc1 = 0;  
    static uint32_t loc_acc2 = 0;  
    static uint32_t loc_m2_carry_prev = 0;  
    static uint32_t loc_rand_state = DDS_RAND_SEED_INIT;  
  
    static volatile uint32_t *clkdiv_reg = nullptr;  
    static uint32_t poll_cnt = 0;  
  
    if (dds_sm < 0) { clkdiv_reg = nullptr; return; }   // init ещё не был    
    if (clkdiv_reg == nullptr) {    
        clkdiv_reg = &dds_pio->sm[dds_sm].clkdiv;    
    }    
  
    // Разряженный опрос флага обмена (раз в 64 итерации)  
    if ((poll_cnt & ((1u << 6) - 1u)) == 0u) {    
        if (__builtin_expect(dds_tone_changed && dds_spin_lock != nullptr, 0)) {    
            uint32_t save = spin_lock_blocking(dds_spin_lock);    
            l_step  = (int32_t)dds_step;  
            l_int   = (int32_t)dds_target_pio_int;  
            l_frac  = (int32_t)dds_target_pio_frac;  
            l_dmask = dds_frac_dither_mask;  
            if (dds_dither_reset_pending) {  
                loc_acc1 = 0;  
                loc_acc2 = 0;  
                loc_m2_carry_prev = 0;  
                loc_rand_state = dds_xorshift_state;  
                dds_dither_reset_pending = false;  
            }  
            // При обычной смене тона накопители живут — фаза не прыгает  
            dds_tone_changed = false;  
            spin_unlock(dds_spin_lock, save);  
        }  
    }  
    poll_cnt++;  
  
    // === 1. ГПСЧ XORSHIFT32 ===  
    loc_rand_state ^= loc_rand_state << 13;  
    loc_rand_state ^= loc_rand_state >> 17;  
    loc_rand_state ^= loc_rand_state << 5;  
  
    // === 2. RPDF-дизер целой части шага (4 бита) ===  
    int32_t r_bits = (int32_t)(loc_rand_state & 0x0Fu);  
    int32_t step = l_step + ((r_bits << 1) - 15);  
  
    int32_t total_correction = 0;  
  
    // === 3. Автономное переключение порядка MASH ===  
    if (l_dmask == 0u) {  
        // ВЧ-режим: однокаскадный MASH-1 (0 или +1)  
        uint32_t old_acc = loc_acc1;  
        loc_acc1 += (uint32_t)step;  
        total_correction = (loc_acc1 < old_acc);  
    } else {  
        // НЧ-режим: каскадный MASH-1-1  
        uint32_t carry1 = __builtin_add_overflow(loc_acc1, (uint32_t)step,  
                                                 &loc_acc1) ? 1u : 0u;  
        uint32_t carry2 = __builtin_add_overflow(loc_acc2, loc_acc1,  
                                                 &loc_acc2) ? 1u : 0u;  
        total_correction = (int32_t)carry1 + (int32_t)carry2 -  
                           (int32_t)loc_m2_carry_prev;  
        loc_m2_carry_prev = carry2;  
    }  
  
    // === 4. Сборка текущей фракции ===  
    int32_t current_frac = l_frac + total_correction;  
    int32_t current_int  = l_int;  
  
    // === 5. TPDF FRAC-дизер ===  
    if (l_dmask != 0u) {  
        uint32_t r1 = (loc_rand_state >> 8)  & l_dmask;  
        uint32_t r2 = (loc_rand_state >> 16) & l_dmask;  
        current_frac += (int32_t)(r1 + r2) - (int32_t)l_dmask;  
    }  
  
    // Арифметическая нормализация знака (ASRS на M0+)  
    current_int  += (current_frac >> 8);  
    current_frac &= 0xFF;  
  
    *clkdiv_reg = ((uint32_t)current_int << 16) |  
                  ((uint32_t)current_frac << 8);  
}  
  
// ----------------------------------------------------------------------------  
// Метрика кандидата автотюна  
// ----------------------------------------------------------------------------  
  
// Минимальное кольцевое расстояние dds_step до якорей k/8 (единицы 2^-32)  
static uint32_t dds_step_min_dist_to_k8(uint32_t step) {  
    uint32_t best = (1u << 28);  
    for (uint32_t k = 0; k < 8; k++) {  
        uint32_t a = k << 29;  
        uint32_t d = step - a;  
        if (d > 0x80000000u) d = 0u - d;  
        if (d < best) best = d;  
    }  
    return best;  
}  
  
// Штраф за мощность спура: pen ~ A/D²  
static uint64_t dds_frac_spur_power_pen(uint16_t pio_int, uint8_t pio_frac) {  
    if (pio_frac == 0) return 0;  
    uint64_t D_x256 = (uint64_t)pio_int * 256ULL + pio_frac;  
    uint64_t A      = (uint64_t)pio_frac * (256u - pio_frac);  
    return ((uint64_t)A << 46) / (D_x256 * D_x256);  
}  
  
// Ближайший FRAC8-спур среди первых 4 гармоник переполнения дробного байта  
static uint64_t dds_frac_spur_min_off_hz(uint16_t pio_int, uint8_t pio_frac,  
                                           uint64_t clk_sys_hz) {  
    if (pio_frac == 0) return UINT64_MAX;  
    uint64_t div_x256 = (uint64_t)pio_int * 256ULL + pio_frac;  
    if (div_x256 == 0) return UINT64_MAX;  
    uint64_t best = UINT64_MAX;  
    for (uint32_t k = 1; k <= 4; k++) {  
        uint32_t m  = ((uint32_t)pio_frac * k) & 0xFFu;  
        uint32_t fd = (m < 256u - m) ? m : 256u - m;  
        if (fd == 0) continue;  
        uint64_t off = clk_sys_hz * fd / div_x256;  
        if (off < best) best = off;  
    }  
    return best;  
}  
  
// Оценка уровня главной пары FRAC8-спуров, dBc (калибровано на -21 dB)  
static float dds_frac_spur_level_db(uint16_t pio_int, uint8_t pio_frac) {  
    if (pio_frac == 0 || pio_int == 0) return -999.0f;  
    float D  = (float)pio_int + (float)pio_frac / 256.0f;  
    float f  = (float)pio_frac;  
    float p2 = f * (256.0f - f);  
    float lvl = 10.0f * log10f(p2 / (32.0f * 9.8696f * D * D));  
    return lvl - 21.0f;  
}  
  
// Параметры PIO-делителя Q8.8 + 32-битный DDS-остаток для цели в мГц  
static VfoParameters dds_calc_params_mhz(uint64_t clk_sys_hz,  
                                           uint64_t mhz_target) {  
    if (mhz_target < 100000000ULL)   mhz_target = 100000000ULL;    // 0.1 МГц  
    if (mhz_target > 40000000000ULL) mhz_target = 40000000000ULL;  // 40 МГц  
  
    uint64_t vfo_denom = mhz_target * 2ULL;   // меандр: 2 такта на период  
  
    // Делитель PIO 16.8: int + frac8/256  
    uint64_t pio_div_fixed8 = ((clk_sys_hz * 256ULL) * 1000ULL) / vfo_denom;  
    uint8_t  frac8 = (uint8_t)(pio_div_fixed8 & 0xFFu);  
  
    VfoParameters params;  
    params.pio_int  = pio_div_fixed8 >> 8;  
    params.pio_frac = frac8;  
    params.target_freq_chz = (uint32_t)(mhz_target / 10ULL);  
  
    if (params.pio_int < 2) {  
        params.pio_int  = 2;  
        params.pio_frac = 0;  
    }  
  
    // Суб-LSB остаток -> dds_step (переносы на итерацию · 2^32)  
    uint64_t clk_sys_rem   = ((clk_sys_hz * 256ULL) * 1000ULL) % vfo_denom;  
    uint64_t intermediate  = (clk_sys_rem << 16) / vfo_denom;  
    uint64_t remainder_low = (clk_sys_rem << 16) % vfo_denom;  
    params.dds_step = (uint32_t)((intermediate << 16) +  
                               ((remainder_low << 16) / vfo_denom));  
  
    // Нечётность шага: gcd(step,2^32)=1 -> период 2^32, гребёнка в полку  
    if (params.dds_step != 0) params.dds_step |= 1u;  
  
    return params;  
}  
  
static uint64_t dds_pll_metric_verbose(uint64_t clk_sys_hz, uint64_t target_mhz,  
                                       MetricBreakdown *b, VfoParameters *out) {  
    VfoParameters test = dds_calc_params_mhz(clk_sys_hz, target_mhz);  
    if (out) *out = test;  
  
    memset(b, 0, sizeof(MetricBreakdown));  
    b->frac = test.pio_frac;  
    b->raw_step = test.dds_step;  
  
    // Идеальный узел  
    if (test.pio_frac == 0 && test.dds_step == 0) return 0;  
  
    // 1a. Уровень FRAC8-спура + близость  
    uint64_t spur_off = dds_frac_spur_min_off_hz(test.pio_int, test.pio_frac,  
                                                   clk_sys_hz);  
    b->spur_power_pen = dds_frac_spur_power_pen(test.pio_int, test.pio_frac);  
    if (spur_off != UINT64_MAX && spur_off < DDS_SPUR_HORIZON_HZ) {  
        uint64_t prox   = DDS_SPUR_HORIZON_HZ - spur_off;  
        uint64_t prox_q = prox / 1024ULL;  
        b->spur_power_pen += (prox_q * prox_q * prox_q) << 4;  
    }  
    b->total_metric += b->spur_power_pen;  
  
    // 2. Цена frac=0: вся дробная работа на MASH  
    if (test.pio_frac == 0) {  
        uint64_t act = (test.dds_step <= (0xFFFFFFFFu - test.dds_step))  
                    ? (uint64_t)test.dds_step  
                    : (0xFFFFFFFFu - (uint64_t)test.dds_step);  
        b->total_metric += (act >> 4) + (1ULL << 36);  
    }  
  
    // 2b. Простые дроби FRAC8 -> короткий период -> когерентный спур  
    {  
        uint32_t f = test.pio_frac;  
        uint32_t ctz = (f == 0) ? 8 : (uint32_t)__builtin_ctz(f);  
        b->ctz_val = ctz;  
        if (ctz >= 5) {  
            b->ctz_penalty = (1ULL << (ctz + 26)) + (1ULL << 33);  
        }  
        b->total_metric += b->ctz_penalty;  
    }  
  
    // 3. Подошва: clk·int к эталону 400M·55  
    {  
        const uint64_t DEN_REF = 400000000ULL * 55ULL;  
        uint64_t dens = clk_sys_hz * (uint64_t)test.pio_int;  
        b->clk_penalty = (dens < DEN_REF)  
            ? ((DEN_REF - dens) * (1ULL << 30)) / DEN_REF : 0;  
        b->total_metric += b->clk_penalty;  
    }  
  
    // 3b. Близость dds_step к якорям k/8 -> idle-тоны MASH  
    if (test.dds_step != 0) {  
        uint32_t dist_k8 = dds_step_min_dist_to_k8(test.dds_step);  
        b->center_dist = dist_k8;  
        if (dist_k8 < DDS_K8_BELT) {  
            uint64_t deficit = (uint64_t)(DDS_K8_BELT - dist_k8);  
            b->mash_penalty = (deficit * deficit) >> 14;  
        }  
        b->total_metric += b->mash_penalty;  
    }  
  
    // 4. Запрет малых INT  
    if (test.pio_int < 4) {  
        b->int_penalty = DDS_INT_PENALTY;  
        b->total_metric += b->int_penalty;  
    }  
  
    // Level-пенальти: спуры хуже -30 dBc дорожают квадратично  
    if (test.pio_frac != 0 && test.pio_int != 0) {  
        float lvl_db = dds_frac_spur_level_db(test.pio_int, test.pio_frac);  
        if (lvl_db > -30.0f) {  
            float over = lvl_db + 30.0f;  
            uint64_t base = (uint64_t)(over * over) << 22;  
            float kdist;  
            if      (spur_off == UINT64_MAX)          kdist = 1.0f;  
            else if (spur_off >= DDS_SPUR_HORIZON_HZ) kdist = 0.1f;  
            else kdist = 1.0f - 0.9f * ((float)spur_off /  
                                        (float)DDS_SPUR_HORIZON_HZ);  
            uint64_t pen = (uint64_t)((double)base * kdist);  
            b->spur_power_pen += pen;  
            b->total_metric   += pen;  
        }  
    }  
  
    return b->total_metric;  
}  
  
static uint64_t dds_pll_metric(uint64_t clk_sys_hz, uint64_t target_mhz,  
                               VfoParameters *out) {  
    MetricBreakdown b;  
    return dds_pll_metric_verbose(clk_sys_hz, target_mhz, &b, out);  
}  
  
// ----------------------------------------------------------------------------  
// Автотюн: матричный скан refdiv × fbdiv × (p1,p2) с метрикой спуров  
// ----------------------------------------------------------------------------  
PllConfig vfo_dds_find_optimal_pll(unsigned long target_freq_hz, unsigned long long max_clk_limit) {  
    uint64_t crystal_hz = (uint64_t)calibrated_xosc_hz();  
    uint64_t target_mhz = (uint64_t)target_freq_hz * 1000ULL; // мГц  
  
    uint64_t clk_limit = (max_clk_limit == 0) ? DDS_CLK_SYS_MAX_HZ  
                                              : max_clk_limit;  
  
    PllConfig best_pll = { 133, 6, 2, 133000000ULL,  
                           (uint32_t)VREG_VOLTAGE_DEFAULT, false, 1 };  
  
    if (target_mhz < 100000000ULL)    target_mhz = 100000000ULL;    // 0.1 МГц  
    if (target_mhz > 40000000000ULL)  target_mhz = 40000000000ULL;  // 40 МГц  
  
    const uint64_t min_allowed_clk = DDS_CLK_SYS_MIN_HZ;  
    const uint64_t max_allowed_clk = clk_limit;  
  
    uint64_t min_dds_metric = UINT64_MAX;  
    uint32_t n_arbit = 0;  
  
    for (uint32_t refdiv = 1; refdiv <= 3; refdiv++) {  
        uint64_t ref_hz = crystal_hz / refdiv;  
        for (uint32_t p1 = 2; p1 <= 7; p1++) {       // p1>=2: p1=1 запрещён  
            for (uint32_t p2 = 1; p2 <= 7; p2++) {  
                if (p1 < p2) continue;               // ВЧ-правило p1>=p2  
                uint32_t pdiv_total = p1 * p2;  
                for (uint32_t fbdiv = 16; fbdiv <= 320; fbdiv++) {  
                    uint64_t vco_hz = ref_hz * fbdiv;  
                    if (vco_hz < DDS_PLL_VCO_MIN_HZ) continue;  
                    if (vco_hz > DDS_PLL_VCO_MAX_HZ) continue;  
  
                    uint64_t clk_sys_hz = vco_hz / (uint64_t)pdiv_total;  
                    if (clk_sys_hz < min_allowed_clk ||  
                        clk_sys_hz > clk_limit) continue;  
  
                    VfoParameters test;  
                    MetricBreakdown brk;  
                    uint64_t cur_metric =  
                        dds_pll_metric_verbose(clk_sys_hz, target_mhz,  
                                               &brk, &test);  
                    if (test.pio_int < 2) continue;  
  
                    // Адаптивный гейт плотности коррекции clk·int  
                    {  
                        uint64_t f_out_hz = target_mhz / 1000ULL;  
                        uint64_t prod_max = (max_allowed_clk * max_allowed_clk) /  
                                            (2ULL * f_out_hz);  
                        uint64_t gate = 4000000000ULL;  
                        uint64_t cap  = (prod_max * 9ULL) / 10ULL;  
                        if (gate > cap) gate = cap;  
                        if (clk_sys_hz * (uint64_t)test.pio_int < gate) continue;  
                    }  
  
                    // Класс 1: запретный пояс FRAC8 (k=1..4) + простые дроби  
                    uint64_t spur_off_hz =  
                        dds_frac_spur_min_off_hz(test.pio_int, test.pio_frac,  
                                                   clk_sys_hz);  
                    bool simple_frac = false;  
                    if (test.pio_frac != 0u &&  
                        test.pio_int <= DDS_SIMPLE_FRAC_INT_MAX) {  
                        uint32_t danger_zone = (test.pio_int <= 14) ? 16u : 8u;  
                        for (uint32_t n = 2; n <= 4 && !simple_frac; n++) {  
                            for (uint32_t k = 1; k < n; k++) {  
                                uint32_t anchor = (k * 256u) / n;  
                                uint32_t d = (test.pio_frac > anchor)  
                                    ? test.pio_frac - anchor  
                                    : anchor - test.pio_frac;  
                                if (d < danger_zone) { simple_frac = true; break; }  
                            }  
                        }  
                    }  
                    bool frac_forbidden = (test.pio_frac != 0u) &&  
                        ((spur_off_hz < DDS_SPUR_MIN_OFFSET_HZ) || simple_frac);  
  
                    n_arbit++;  
  
                    // Арбитраж: доминирующие штрафы  
                    uint64_t arb_metric = cur_metric;  
                    if (frac_forbidden) arb_metric += (1ULL << 40);  
                    if (test.pio_frac == 0u && test.dds_step != 0u)  
                        arb_metric += (1ULL << 42);  
  
                    bool prefer = (arb_metric < min_dds_metric) ||  
                                  (arb_metric == min_dds_metric &&  
                                   clk_sys_hz > best_pll.clk_sys_hz);  
                    if (prefer) {  
                        min_dds_metric      = arb_metric;  
                        best_pll.fbdiv      = fbdiv;  
                        best_pll.p1         = p1;  
                        best_pll.p2         = p2;  
                        best_pll.refdiv     = refdiv;  
                        best_pll.clk_sys_hz = clk_sys_hz;  
                        best_pll.vsel       = (uint32_t)dds_vsel_for(clk_sys_hz);  
                        best_pll.is_oc      = (clk_sys_hz > DDS_CLK_SYS_NOMINAL_HZ);  
                    }  
                }  
            }  
        }  
    }  
  
    // Пустой скан -> макс. доказанный clk_sys  
    if (n_arbit == 0) {  
        uint64_t best_fb_clk = 0;  
        PllConfig fb_pll = best_pll;  
        for (uint32_t refdiv = 1; refdiv <= 3; refdiv++) {  
            uint64_t ref_hz = crystal_hz / refdiv;  
            for (uint32_t p1 = 2; p1 <= 7; p1++) {  
                for (uint32_t p2 = 1; p2 <= 7; p2++) {  
                    if (p1 < p2) continue;  
                    uint32_t pdiv_total = p1 * p2;  
                    for (uint32_t fbdiv = 16; fbdiv <= 320; fbdiv++) {  
                        uint64_t vco_hz = ref_hz * fbdiv;  
                        if (vco_hz < DDS_PLL_VCO_MIN_HZ) continue;  
                        if (vco_hz > DDS_PLL_VCO_MAX_HZ) continue;  
                        uint64_t clk_sys_hz = vco_hz / (uint64_t)pdiv_total;  
                        if (clk_sys_hz < min_allowed_clk) continue;  
                        if (clk_sys_hz > clk_limit)       continue;  
                        if (clk_sys_hz > best_fb_clk) {  
                            best_fb_clk       = clk_sys_hz;  
                            fb_pll.fbdiv      = fbdiv;  
                            fb_pll.p1         = p1;  
                            fb_pll.p2         = p2;  
                            fb_pll.refdiv     = refdiv;  
                            fb_pll.clk_sys_hz = clk_sys_hz;  
                            fb_pll.vsel       = (uint32_t)dds_vsel_for(clk_sys_hz);  
                            fb_pll.is_oc      = (clk_sys_hz > DDS_CLK_SYS_NOMINAL_HZ);  
                        }  
                    }  
                }  
            }  
        }  
        return (best_fb_clk > 0) ? fb_pll : best_pll;  
    }  
  
    return best_pll;  
}  
  
// ----------------------------------------------------------------------------  
// Таблица тонов  
// ----------------------------------------------------------------------------  
static void dds_rebuild_tone_table(uint64_t base_mhz, uint64_t step_mhz) {  
    for (int i = 0; i < DDS_TONES_COUNT; i++) {  
        uint64_t tone_mhz = base_mhz + ((uint64_t)i * step_mhz);  
        dds_tones[i] = dds_calc_params_mhz(dds_current_clk_sys_hz, tone_mhz);  
    }  
    dds_active_tone = DDS_TONE_NONE;  
}  
  
// ----------------------------------------------------------------------------  
// Инициализация: автотюн pll_sys + PIO SM + таблица тонов  
// base_freq_hz — несущая/базовый тон, step_hz — шаг сетки  
// ----------------------------------------------------------------------------  
void vfo_dds_init(unsigned long base_freq_hz, double step_hz) {  
    dds_inited = false;                       // на время перестройки    
    // Паркуем Core 1    
    bool parked = core_sync_park_core1(0);    
  
    // Глушим выход ДО передёрга PLL (SM может быть ещё не захвачен)    
    if (dds_sm >= 0) {    
        pio_sm_set_enabled(dds_pio, dds_sm, false);    
        pio_sm_set_consecutive_pindirs(dds_pio, dds_sm, dds_pin_freq_out, 1, false);    
    }    
  
    dds_active_tone = DDS_TONE_NONE;  
    dds_xorshift_state = DDS_RAND_SEED_INIT + time_us_32();  
  
    if (dds_spin_lock == nullptr) {  
        int lock_id = spin_lock_claim_unused(true);  
        dds_spin_lock = spin_lock_init(lock_id);  
    }  
  
    // Автотюн: всегда до аппаратного потолка — метрика сама выберет  
    // лучший clk_sys (включая разгон, если он даёт чище спектр/больший D).  
    // vsel под частоту применяется в set_clk_sys.  
    PllConfig target_pll =  
        vfo_dds_find_optimal_pll(base_freq_hz, DDS_CLK_SYS_MAX_HZ);  
  
    uint32_t selected_vsel = target_pll.vsel;  
    if (selected_vsel == 0 || selected_vsel < (uint32_t)VREG_VOLTAGE_1_10) {  
        selected_vsel = (target_pll.clk_sys_hz > DDS_CLK_SYS_NOMINAL_HZ)  
                        ? (uint32_t)dds_vsel_for(target_pll.clk_sys_hz)  
                        : (uint32_t)VREG_VOLTAGE_DEFAULT;  
    }  
  
    dds_set_clk_sys(target_pll, selected_vsel);  
  
    // PIO SM: меандр на dds_pin_freq_out  
    if (!dds_pio_loaded) {    
        int off = pio_add_program(dds_pio, &dds_pio_square_program);    
        if (off < 0) {                       // PIO instruction memory занята    
            if (parked) core_sync_unpark_core1();    
            return;    
        }    
        dds_pio_offset = (unsigned int)off;    
        dds_pio_loaded = true;    
    }    
    if (dds_sm < 0) {    
        dds_sm = pio_claim_unused_sm(dds_pio, true);    
    }    
    pio_sm_config c = pio_get_default_sm_config();    
    sm_config_set_wrap(&c, dds_pio_offset + 0, dds_pio_offset + 1);  
    sm_config_set_set_pins(&c, dds_pin_freq_out, 1);  
    pio_gpio_init(dds_pio, dds_pin_freq_out);  
    pio_sm_set_consecutive_pindirs(dds_pio, dds_sm, dds_pin_freq_out, 1, true);  
    pio_sm_init(dds_pio, dds_sm, dds_pio_offset, &c);  
    pio_sm_set_enabled(dds_pio, dds_sm, true);  
  
    // Сетка тонов  
    dds_base_mhz = (uint64_t)base_freq_hz * 1000ULL;  
    dds_step_mhz = (uint64_t)(step_hz * 1000.0);  
    dds_current_freq_hz = base_freq_hz;  
    dds_rebuild_tone_table(dds_base_mhz, dds_step_mhz);  
    vfo_dds_set_tone_instant(0);  
    vfo_dds_dither_reset();  
  
    dds_tone_changed = true;    
    dds_inited = true;    
    if (parked) core_sync_unpark_core1();    
}    
  
// ----------------------------------------------------------------------------  
// Мгновенная смена тона (FSK): фазово-непрерывно, накопители не сбрасываются  
// ----------------------------------------------------------------------------  
void __not_in_flash_func(vfo_dds_set_tone_instant)(uint8_t tone_index) {    
    if (tone_index >= DDS_TONES_COUNT) return;    
    if (tone_index == dds_active_tone) return;    
    if (dds_spin_lock == nullptr) return;   // init ещё не был    
    
    uint32_t save = spin_lock_blocking(dds_spin_lock);    
    dds_target_pio_int  = dds_tones[tone_index].pio_int;  
    dds_target_pio_frac = dds_tones[tone_index].pio_frac;  
    dds_step            = dds_tones[tone_index].dds_step;  
  
    // Глубина FRAC-дизера по величине делителя (как в референсе)  
    if (dds_narrowband_mode) {    
        dds_frac_dither_mask = 0x00u;   // узкая полоса: без frac-дизера,  
                                        // но MASH (dds_step) работает — он и даёт  
                                        // разрешение в доли Гц для FSK  
    } else if (dds_target_pio_int >= 38) {  
        dds_frac_dither_mask = 0x03u;   // ±3 (НЧ)  
    } else if (dds_target_pio_int >= 19) {  
        dds_frac_dither_mask = 0x01u;   // ±1 (СЧ)  
    } else {  
        dds_frac_dither_mask = 0x00u;   // off (ВЧ)  
    }  
  
    dds_tone_changed = true;            // флаг последним  
    spin_unlock(dds_spin_lock, save);  
  
    dds_active_tone = tone_index;  
}  
  
// Полный сброс MASH-накопителей — только при init/перестройке  
void __not_in_flash_func(vfo_dds_dither_reset)(void) {    
    if (dds_spin_lock == nullptr) return;    
    uint32_t save = spin_lock_blocking(dds_spin_lock);    
    dds_dither_reset_pending = true;  
    spin_unlock(dds_spin_lock, save);  
}  
  
// Ключевание: направление пина PIO (меандр на пине / пин в input)  
void __not_in_flash_func(vfo_dds_operation_set)(bool key_down) {      
    if (dds_sm < 0) { dds_running = false; return; }   // PIO не поднят    
    pio_sm_set_consecutive_pindirs(dds_pio, dds_sm, dds_pin_freq_out, 1, key_down);      
    dds_running = key_down;      
}    
  
// Узкополосный режим: FRAC-дизер выключен  
void vfo_dds_set_narrowband(bool on) {    
    if (dds_spin_lock == nullptr) { dds_narrowband_mode = on ? 1u : 0u; return; }    
    uint32_t save = spin_lock_blocking(dds_spin_lock);    
    dds_narrowband_mode = on ? 1u : 0u;  
    spin_unlock(dds_spin_lock, save);  
}  
  
// ----------------------------------------------------------------------------  
// Boost: разгон под конкретную частоту / возврат на номинал  
// ----------------------------------------------------------------------------  
void vfo_dds_clk_boost_enter(unsigned int target_freq_hz) {  
    if (target_freq_hz == 0) {  
        dds_clk_boosted = true;  
        return;  
    }  
  
    PllConfig opt = vfo_dds_find_optimal_pll(target_freq_hz, DDS_CLK_SYS_MAX_HZ);  
  
    // Если текущая clk_sys не хуже — мягкий ретюн без перестройки PLL  
    uint64_t target_mhz = (uint64_t)target_freq_hz * 1000ULL;  
    VfoParameters dummy;  
    uint64_t metric_opt = dds_pll_metric(opt.clk_sys_hz, target_mhz, &dummy);  
    uint64_t metric_cur = dds_pll_metric(dds_current_clk_sys_hz, target_mhz, &dummy);  
  
    if (metric_opt >= metric_cur || opt.clk_sys_hz == dds_current_clk_sys_hz) {      
        dds_base_mhz = (uint64_t)target_freq_hz * 1000ULL;      
        dds_current_freq_hz = target_freq_hz;      
        dds_rebuild_tone_table(dds_base_mhz, dds_step_mhz);      
        vfo_dds_set_tone_instant(0);      
        busy_wait_us(10);      
        dds_clk_boosted = true;      
        return;      
    }      
  
    // Полный ретюн: парк Core 1 -> перестройка -> таблица -> тон  
    bool parked = core_sync_park_core1(0);  
  
    uint32_t vsel = opt.vsel;  
    if (vsel == 0 || vsel < (uint32_t)VREG_VOLTAGE_1_10) {  
        vsel = (uint32_t)dds_vsel_for(opt.clk_sys_hz);  
    }  
    dds_set_clk_sys(opt, vsel);  
  
    dds_rebuild_tone_table(dds_base_mhz, dds_step_mhz);  
    vfo_dds_set_tone_instant(0);  
    dds_tone_changed = true;  
  
    if (parked) core_sync_unpark_core1();  
    dds_clk_boosted = true;  
}  
  
void vfo_dds_clk_boost_exit(void) {  
    if (!dds_clk_boosted) return;  
  
    bool parked = core_sync_park_core1(0);  
    dds_set_clk_sys(dds_pll_nominal, VREG_VOLTAGE_DEFAULT);  
    dds_rebuild_tone_table(dds_base_mhz, dds_step_mhz);  
    vfo_dds_set_tone_instant(0);  
    vfo_dds_dither_reset();  
    if (parked) core_sync_unpark_core1();  
  
    dds_clk_boosted = false;  
}  
  
// ----------------------------------------------------------------------------  
// Диагностика  
// ----------------------------------------------------------------------------  
uint32_t vfo_dds_current_freq_hz(void) { return dds_current_freq_hz; }    
uint64_t vfo_dds_clk_sys_hz(void)      { return dds_current_clk_sys_hz; }      
bool     vfo_dds_running(void)         { return dds_running; }    
bool     vfo_dds_inited(void)          { return dds_inited; }    
  
// ============================================================================  
// VfoEngine-обёртка: бэкенд PIO-DDS для vfo.cpp  
// ============================================================================  

/* Размах дизера, Гц: насколько уходит мгновенная частота при коррекции  
   clkdiv на ±1 единицу frac (1/256 такта). MASH даёт corr -1..+2,  
   поэтому реальный размах до 2× от возвращаемого значения. */  
static double dds_dither_swing_hz(uint8_t tone_index) {  
    const VfoParameters& t = dds_tones[tone_index];  
    double D = (double)t.pio_int + (double)t.pio_frac / 256.0 +  
               (double)t.dds_step / (256.0 * 4294967296.0);  
    if (D <= 0.0) return 0.0;  
    double f0 = (double)dds_current_clk_sys_hz / (2.0 * D);  
    double f1 = (double)dds_current_clk_sys_hz / (2.0 * (D + 1.0 / 256.0));  
    return f0 - f1;   // Гц на единицу frac  
}  

static bool pdds_eng_init(void) {  
    return true;   // PIO/спинлок лениво поднимаются в prepare_grid  
}  

/* Расстояние dds_step до ближайшего целого (0 или 2^32): 0 = чистый узел,  
   2^31 = худший случай (максимальный дизер). */  
static inline uint32_t dds_step_dist(uint32_t st) {  
    return (st < (0xFFFFFFFFu - st)) ? st : (0xFFFFFFFFu - st);  
}  

static bool pdds_eng_prepare_grid(uint64_t base_mHz, uint64_t step_mHz, uint8_t ntones) {    
    if (ntones == 0 || ntones > DDS_TONES_COUNT) return false;    
    uint32_t base_hz = (uint32_t)(base_mHz / 1000ULL);    
    double   step_hz = (double)step_mHz / 1000.0;    
    
    // Minimax по опорным тонам: автотюн от каждого тона сетки, для каждого    
    // кандидата clk_sys считаем step всех тонов и берём clk_sys, где    
    // ХУДШИЙ step_dist минимален — все тона дизерят умеренно, вместо    
    // одного чистого (step=0) и одного шумного (step~97%).    
    PllConfig best_pll;    
    memset(&best_pll, 0, sizeof(best_pll));    
    uint32_t best_worst = 0xFFFFFFFFu;    
    
    for (uint8_t a = 0; a < ntones; a++) {    
        uint32_t anchor_hz = (uint32_t)((base_mHz + step_mHz * a) / 1000ULL);    
        PllConfig cand = vfo_dds_find_optimal_pll(anchor_hz, DDS_CLK_SYS_MAX_HZ);    
    
        uint32_t worst = 0;    
        for (uint8_t i = 0; i < ntones; i++) {    
            uint64_t tone_mhz = base_mHz + step_mHz * i;    
            VfoParameters tp = dds_calc_params_mhz(cand.clk_sys_hz, tone_mhz);    
            uint32_t d = dds_step_dist(tp.dds_step);    
            if (d > worst) worst = d;    
        }    
        if (worst < best_worst) {    
            best_worst = worst;    
            best_pll   = cand;    
        }    
    }    
    
    // Применяем выбранный clk_sys: vfo_dds_init сам перезапустит автотюн    
    // от base_hz — поэтому перестройку делаем здесь вручную, а таблицу    
    // тонов пересчитываем под best_pll.clk_sys_hz.    
    bool parked = core_sync_park_core1(0);    
    if (dds_sm >= 0) {    
        pio_sm_set_enabled(dds_pio, dds_sm, false);    
        pio_sm_set_consecutive_pindirs(dds_pio, dds_sm, dds_pin_freq_out, 1, false);    
    }    
    dds_inited = false;    
    dds_active_tone = DDS_TONE_NONE;    
    dds_xorshift_state = DDS_RAND_SEED_INIT + time_us_32();    
    if (dds_spin_lock == nullptr) {    
        int lock_id = spin_lock_claim_unused(true);    
        dds_spin_lock = spin_lock_init(lock_id);    
    }    
    
    uint32_t vsel = best_pll.vsel;    
    if (vsel == 0 || vsel < (uint32_t)VREG_VOLTAGE_1_10)    
        vsel = (uint32_t)dds_vsel_for(best_pll.clk_sys_hz);    
    dds_set_clk_sys(best_pll, vsel);    
    
    // PIO SM — как в vfo_dds_init    
    if (!dds_pio_loaded) {    
        int off = pio_add_program(dds_pio, &dds_pio_square_program);    
        if (off < 0) { if (parked) core_sync_unpark_core1(); return false; }    
        dds_pio_offset = (unsigned int)off;    
        dds_pio_loaded = true;    
    }    
    if (dds_sm < 0) dds_sm = pio_claim_unused_sm(dds_pio, true);    
    pio_sm_config c = pio_get_default_sm_config();    
    sm_config_set_wrap(&c, dds_pio_offset + 0, dds_pio_offset + 1);    
    sm_config_set_set_pins(&c, dds_pin_freq_out, 1);    
    pio_gpio_init(dds_pio, dds_pin_freq_out);    
    pio_sm_set_consecutive_pindirs(dds_pio, dds_sm, dds_pin_freq_out, 1, true);    
    pio_sm_init(dds_pio, dds_sm, dds_pio_offset, &c);    
    pio_sm_set_enabled(dds_pio, dds_sm, true);    
    
    dds_base_mhz = base_mHz;    
    dds_step_mhz = step_mHz;    
    dds_current_freq_hz = base_hz;    
    dds_rebuild_tone_table(dds_base_mhz, dds_step_mhz);    
    vfo_dds_set_tone_instant(0);    
    vfo_dds_dither_reset();    
    dds_tone_changed = true;    
    dds_inited = true;    
    if (parked) core_sync_unpark_core1();    
    
    Serial.printf("[PDDS] init: base=%lu step=%lu clk_sys=%llu worst_step=%lu\n",    
                  (unsigned long)base_hz, (unsigned long)step_hz,    
                  (unsigned long long)dds_current_clk_sys_hz,    
                  (unsigned long)best_worst);    
    for (uint8_t i = 0; i < ntones; i++) {    
        const VfoParameters& t = dds_tones[i];    
        Serial.printf("[PDDS] tone%u: int=%u frac=%u step=%lu swing=%lu Hz/frac\n",    
                      i, (unsigned)t.pio_int, (unsigned)t.pio_frac,    
                      (unsigned long)t.dds_step,    
                      (unsigned long)dds_dither_swing_hz(i));    
    }    
    return dds_inited;    
}    
  
static bool pdds_eng_start(void) {  
    vfo_dds_operation_set(true);    // пин на выход — несущая/тон0  
    return true;  
}  
  
static void pdds_eng_stop(void) {  
    vfo_dds_operation_set(false);   // пин в input  
}  
  
static bool pdds_eng_set_tone(uint8_t idx) {  
    if (idx >= DDS_TONES_COUNT) return false;  
    vfo_dds_set_tone_instant(idx);  // фазово-непрерывный FSK  
    return true;  
}  
  
static void pdds_eng_poll(void) { /* дизер в vfo_dds_poll() на Core 1 */ }  
  
static bool pdds_eng_is_ready(void) { return dds_inited; }    
  
static uint64_t pdds_eng_actual_mHz(void) {  
    // f_act тона0 = clk_sys / (2·D), D = int + frac/256 + step/(256·2^32)  
    const VfoParameters& t = dds_tones[0];  
    double D = (double)t.pio_int + (double)t.pio_frac / 256.0 +  
               (double)t.dds_step / (256.0 * 4294967296.0);  
    if (D <= 0.0) return 0;  
    return (uint64_t)((double)dds_current_clk_sys_hz / (2.0 * D) * 1000.0);  
}  

static const VfoEngine s_pdds_engine = {  
    pdds_eng_init, pdds_eng_prepare_grid, pdds_eng_start, pdds_eng_stop,  
    pdds_eng_set_tone, pdds_eng_poll, pdds_eng_is_ready, pdds_eng_actual_mHz  
};  
  
const VfoEngine* vfo_engine_pdds(void) { return &s_pdds_engine; }
