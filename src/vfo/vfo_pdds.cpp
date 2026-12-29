// ============================================================================
// src/vfo/vfo_pdds.cpp — реализация PIO-DDS синтезатора, солвера PLL и дизера
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "vfo_pdds.h"  
#include "vfo_dds.h"
#include "../trx/core_sync.h"
#include "../storage/config_parser.h"
#include "../watchdog.h"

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
  
extern HwConfig hw_cfg;  
  
// ----------------------------------------------------------------------------  
// Константы метрики автотюна (как в референсе)  
// ----------------------------------------------------------------------------  
#define PDDS_INT_PENALTY        500000000ULL  
#define PDDS_SPUR_MIN_OFFSET_HZ 1000000ULL  
#define PDDS_K8_BELT            (1u << 25)  
#define PDDS_SPUR_HORIZON_HZ    3000000ULL  
// frac=0+dds_step (1-битный перенос без MASH-2) запрещён на всех частотах:
// везде при dds_step != 0 выгоднее дробный делитель с MASH-1-1 + RPDF (dmask=3).
#define PDDS_FRAC0_OK_MAX_HZ    0ULL    
// swing (Гц на frac-LSB) выше порога — квадратичный штраф в метрике    
#define PDDS_SWING_WARN_HZ      50ULL    

// ----------------------------------------------------------------------------  
// Типы  
// ----------------------------------------------------------------------------  
struct PddsMetricBreakdown {  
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
// Прототипы  
// ----------------------------------------------------------------------------  
static void __not_in_flash_func(pdds_detach_peripheral_clock)(void);  
static bool __not_in_flash_func(pdds_set_clk_sys)(const PddsPllConfig& cfg, uint32_t vsel);
static PddsToneParams pdds_calc_params_mhz(uint64_t clk_sys_hz, uint64_t mhz_target);  
static uint64_t pdds_pll_metric_verbose(uint64_t clk_sys_hz, uint64_t target_mhz,  
                                        PddsMetricBreakdown *b, PddsToneParams *out);  
static uint64_t pdds_pll_metric(uint64_t clk_sys_hz, uint64_t target_mhz,  
                                PddsToneParams *out);  
static float    pdds_frac_spur_level_db(uint16_t pio_int, uint8_t pio_frac);  
static uint64_t pdds_frac_spur_min_off_hz(uint16_t pio_int, uint8_t pio_frac,  
                                          uint64_t clk_sys_hz);  
static void     pdds_rebuild_tone_table(uint64_t base_mhz, uint64_t step_mhz);
static vreg_voltage pdds_vsel_for(uint64_t clk_hz);

static bool vfo_pdds_init_mhz(uint64_t base_mHz,
                              uint64_t step_mHz,
                              bool allow_clean_snap);
  
// ----------------------------------------------------------------------------  
// Состояние  
// ----------------------------------------------------------------------------  
PddsPllConfig pdds_pll_nominal = { 133, 6, 2, 133000000ULL,  
                                   (uint32_t)VREG_VOLTAGE_DEFAULT, false, 1 };  
  
volatile bool pdds_clk_boosted = false;  
  
static PIO          pdds_pio = pio0;  
static int          pdds_sm  = -1;  
static unsigned int pdds_pio_offset = 0;  
static bool         pdds_pio_loaded = false;  
  
PddsToneParams __attribute__((section(".time_critical.pdds_tones")))  
    pdds_tones[PDDS_TONES_COUNT];  
  
static uint8_t          pdds_active_tone = PDDS_TONE_NONE;  
static uint8_t          pdds_active_pin  = 255;   // 255 = не сконфигурирован
static volatile bool    pdds_tone_changed = false;  
static volatile bool    pdds_dither_reset_pending = false;  
  
static spin_lock_t* pdds_spin_lock = nullptr;  
  
static volatile uint32_t pdds_step            = 0;  
static volatile uint32_t pdds_target_pio_int  = 8;  
static volatile uint32_t pdds_target_pio_frac = 0;  
static volatile uint32_t pdds_frac_dither_mask = 0x03u;  
volatile uint8_t pdds_narrowband_mode = 0;  
volatile bool    pdds_cw_mode = false;
  
static volatile bool pdds_running = false;  
static volatile bool pdds_inited  = false;  
  
#define PDDS_RAND_SEED_INIT 0xACE1u  
static volatile uint32_t pdds_xorshift_state = PDDS_RAND_SEED_INIT;  
  
uint64_t pdds_current_clk_sys_hz = 0;
static uint64_t pdds_clean_snap_fout_hz = 0;   // f_out чистого узла, 0 = нет snap  
static uint32_t pdds_clean_snap_int_d   = 0;   // целый делитель чистого узла
static uint8_t  pdds_clean_snap_frac    = 0;   // 0 (целый) или 128 (полуцелый 1/2)
static uint64_t pdds_base_mhz = 0;  
static uint64_t pdds_step_mhz = 0;  
  
// PIO-программа меандра (2 такта: set pins,1 / set pins,0)  
static const uint16_t pdds_pio_square_instr[] = { 0xe001, 0xe000 };  
static const pio_program_t pdds_pio_square_program = {  
    .instructions = pdds_pio_square_instr,  
    .length = 2,  
    .origin = -1,  
    .pio_version = 0  
};  
  
// ----------------------------------------------------------------------------  
// Топология: clk_peri -> pll_usb 48 МГц на весь сеанс.  
// Вызывается из setup() ДО TinyUSBDevice вместо vfo_dds_enter().  
// pll_sys остаётся дефолтным — автотюн перестроит под первую частоту.  
// ----------------------------------------------------------------------------  
bool vfo_pdds_enter(void) { return true; }   // no-op: вход в TX делает vfo_pdds_init  
  
// ----------------------------------------------------------------------------  
// Утилиты  
// ----------------------------------------------------------------------------  
static vreg_voltage pdds_vsel_for(uint64_t clk_hz) {  
    if (clk_hz >= 250000000ULL)      return VREG_VOLTAGE_1_30;  
    else if (clk_hz >= 200000000ULL) return VREG_VOLTAGE_1_25;  
    else if (clk_hz > 133000000ULL)  return VREG_VOLTAGE_1_15;  
    return VREG_VOLTAGE_DEFAULT;  
}  
  
static void __not_in_flash_func(pdds_detach_peripheral_clock)(void) {  
    clock_configure(clk_peri, 0,  
        CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,  
        48 * 1000000, 48 * 1000000);  
}  
  
// ----------------------------------------------------------------------------  
// Перестройка pll_sys + vreg (двухранговый сдвиг, BAUDR-fix, LOCK-мониторинг,  
// самопроверка с ре-секвенсом — как в референсе)  
// ----------------------------------------------------------------------------  
static bool __not_in_flash_func(pdds_set_clk_sys)(const PddsPllConfig& cfg_in,  
                                                  uint32_t vsel) {  
    PddsPllConfig cfg = cfg_in;  
    if (cfg.refdiv == 0) cfg.refdiv = 1;  
    if (cfg.p1 < 2) cfg = pdds_pll_nominal;  
  
    uint32_t xosc = (uint32_t)calibrated_xosc_hz();  
    uint32_t target_clk_hz = (uint32_t)(((uint64_t)cfg.fbdiv * xosc) /  
                             (uint64_t)(cfg.refdiv * cfg.p1 * cfg.p2));  
    if (pdds_current_clk_sys_hz == 0)  
        pdds_current_clk_sys_hz =  
            frequency_count_khz(CLOCKS_FC0_SRC_VALUE_CLK_SYS) * 1000u;  
    bool is_overclocking = (target_clk_hz > pdds_current_clk_sys_hz);  
  
    if (is_overclocking) {  
        vreg_set_voltage((vreg_voltage)vsel);  
        busy_wait_us(500);  
    }  
  
    pdds_detach_peripheral_clock();  
    uint32_t ints_status = save_and_disable_interrupts();  
  
    clock_configure(clk_sys,  
        CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
        CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,  
        xosc, xosc);  
  
    uint64_t ref_hz = ((uint64_t)xosc + cfg.refdiv - 1u) / cfg.refdiv;  
    uint32_t vco_nominal_hz = (uint32_t)(ref_hz * (uint64_t)cfg.fbdiv);  
  
    pll_init(pll_sys, cfg.refdiv, vco_nominal_hz, cfg.p1, cfg.p2);  
    uint32_t timeout = 20000;  
    while (!(pll_sys_hw->cs & PLL_CS_LOCK_BITS) && --timeout) {
        tight_loop_contents();
        if ((timeout & 0x3FF) == 0) watchdog_update();   // кормить WD каждые ~1024 итерации
    }
    if (timeout == 0) {
        // PLL не захватил LOCK — не переключаем clk_sys на PLL_SYS
        // (остаёмся на XOSC, возвращаем номинал)
        clock_configure(clk_sys,
            CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,
            CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,
            xosc, xosc);
        pdds_current_clk_sys_hz = xosc;   // реально на XOSC, не номинал
        restore_interrupts(ints_status);
        return false;
    }
  
    const uint32_t FLASH_SAFE_MAX_HZ = 48000000u;  
    uint32_t ssi_baud = (target_clk_hz + FLASH_SAFE_MAX_HZ - 1) / FLASH_SAFE_MAX_HZ;  
    ssi_baud = (ssi_baud + 1u) & ~1u;  
    if (ssi_baud < 2u)  ssi_baud = 2u;  
    if (ssi_baud > 34u) ssi_baud = 34u;  
    ssi_hw->ssienr = 0;  
    ssi_hw->baudr  = ssi_baud;  
    ssi_hw->ssienr = 1;  
  
    clock_configure(clk_sys,  
        CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
        CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
        target_clk_hz, target_clk_hz);  
  
    restore_interrupts(ints_status);  
  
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
        while (!(pll_sys_hw->cs & PLL_CS_LOCK_BITS) && --timeout) {
            tight_loop_contents();
            if ((timeout & 0x3FF) == 0) watchdog_update();   // кормить WD
        }
        if (timeout == 0) {
            // PLL не захватил LOCK — остаёмся на XOSC
            clock_configure(clk_sys,
                CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,
                CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,
                xosc, xosc);
            pdds_current_clk_sys_hz = xosc;
            restore_interrupts(ints2);
            return false;
        }
        clock_configure(clk_sys,  
            CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
            CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
            target_clk_hz, target_clk_hz);  
        restore_interrupts(ints2);  
        wd_report(WD_CH_MAIN_LOOP);   // кормить WD после каждой попытки
    }  
  
    if (!locked_ok) {  
        clock_configure(clk_sys,  
            CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
            CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,  
            xosc, xosc);  
        uint64_t ref_fb = ((uint64_t)xosc + pdds_pll_nominal.refdiv - 1u) /  
                          pdds_pll_nominal.refdiv;  
        pll_init(pll_sys, pdds_pll_nominal.refdiv,  
                 (uint32_t)(ref_fb * (uint64_t)pdds_pll_nominal.fbdiv),  
                 pdds_pll_nominal.p1, pdds_pll_nominal.p2);  
        timeout = 20000;  
        while (!(pll_sys_hw->cs & PLL_CS_LOCK_BITS) && --timeout)  
            tight_loop_contents();  
        if (timeout == 0) {
            // Даже номинал не захватил LOCK — остаёмся на XOSC
            clock_configure(clk_sys,
                CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,
                CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,
                xosc, xosc);
            pdds_current_clk_sys_hz = xosc;
            return false;
        }
        clock_configure(clk_sys,  
            CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
            CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,  
            pdds_pll_nominal.clk_sys_hz, pdds_pll_nominal.clk_sys_hz);  
        pdds_current_clk_sys_hz = pdds_pll_nominal.clk_sys_hz;
        return false;  
    }  
  
    if (!is_overclocking) {  
        busy_wait_us(100);  
        vreg_set_voltage((vreg_voltage)vsel);  
    }  
  
    // clk_peri остаётся на pll_usb — автотюн не таскает APB-периферию  
    clock_configure(clk_peri, 0,  
        CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,  
        48000000u, 48000000u);  
  
    pdds_current_clk_sys_hz = cfg.clk_sys_hz;
    return true;
}
  
// ----------------------------------------------------------------------------  
// Тело дизера — из loop1() на Core 1. MASH-1-1 + RPDF + TPDF.  
// ----------------------------------------------------------------------------  
void __not_in_flash_func(vfo_pdds_poll)(void) {  
    static uint32_t l_step  = 0;  
    static int32_t  l_int   = 8;  
    static int32_t  l_frac  = 0;  
    static uint32_t l_dmask = 0;  
  
    static uint32_t loc_acc1 = 0;  
    static uint32_t loc_acc2 = 0;  
    static uint32_t loc_m2_carry_prev = 0;  
    static uint32_t loc_rand_state = PDDS_RAND_SEED_INIT;    
    
    static volatile uint32_t *clkdiv_reg = nullptr;    
    static uint32_t poll_cnt = 0;    
    static uint32_t last_static_clkdiv = 0xFFFFFFFFu;   // вынесено из блока ниже 
  
    if (pdds_sm < 0) { clkdiv_reg = nullptr; return; }  
    if (clkdiv_reg == nullptr) {  
        clkdiv_reg = &pdds_pio->sm[pdds_sm].clkdiv;  
    }  
  
    // Смена тона — на каждом полле: задержка ~1 мкс вместо ~64 мкс.    
    // Для RTTY 45 бод (22 мс/бит) гейт &63 давал джиттер фронтов FSK    
    // до 64 мкс — декодер терял синхронизацию по битам.    
    if (__builtin_expect(pdds_tone_changed && pdds_spin_lock != nullptr, 0)) {    
        uint32_t save = spin_lock_blocking(pdds_spin_lock);    
        l_step  = pdds_step;    
        l_int   = (int32_t)pdds_target_pio_int;    
        l_frac  = (int32_t)pdds_target_pio_frac;    
        l_dmask = pdds_frac_dither_mask;    
        if (pdds_dither_reset_pending) {    
            loc_acc1 = 0;    
            loc_acc2 = 0;    
            loc_m2_carry_prev = 0;    
            loc_rand_state = pdds_xorshift_state;    
            pdds_dither_reset_pending = false;    
        }    
        pdds_tone_changed = false;        
        spin_unlock(pdds_spin_lock, save);        
        // Смена тона (и ре-init SM с clkdiv=1.0 из default config) —      
        // инвалидируем кэш, чтобы статик-путь записал clkdiv заново.      
        last_static_clkdiv = 0xFFFFFFFFu;      
    }        
    poll_cnt++;    
    
    // Чистый узел: step=0 и dmask=0 — делитель статичен.    
    if (l_step == 0 && l_dmask == 0u) {    
        uint32_t clkdiv = ((uint32_t)l_int << 16) |    
                          (((uint32_t)l_frac & 0xFFu) << 8);    
        if (clkdiv != last_static_clkdiv) {    
            *clkdiv_reg = clkdiv;    
            last_static_clkdiv = clkdiv;    
        }    
        return;    
    }  

    // Два независимых 64-итерационных контура TPDF в SRAM при l_dmask == 0:
    // 1) pdds_cw_mode == true  -> 24-битный TPDF (выделенный путь CW, без изменений);
    // 2) pdds_cw_mode == false -> 25-битный TPDF (цифровые моды и RSID: убирает хрип, не размывая FFT).
    if (l_dmask == 0u) {
        uint32_t base_div = ((uint32_t)l_int << 16) | ((uint32_t)l_frac << 8);
        uint32_t inc_div  = base_div + 0x100u;
        uint32_t r = loc_rand_state;
        uint32_t a = loc_acc1;
        if (pdds_cw_mode) {
            // телеграфный путь
            for (uint32_t k = 0; k < 64u; k++) {
                r ^= r << 13;
                r ^= r >> 17;
                r ^= r << 5;
                int32_t r1 = (int32_t)(r & 0x00FFFFFFu);
                int32_t r2 = (int32_t)((r >> 8) & 0x00FFFFFFu);
                int32_t dither = (r1 + r2) - 0x00FFFFFF;
                uint32_t s = l_step + (uint32_t)dither;
                uint32_t old_a = a;
                a += s;
                *clkdiv_reg = (a < old_a) ? inc_div : base_div;
            }
        } else {
            // цифровой путь
            for (uint32_t k = 0; k < 64u; k++) {
                r ^= r << 13;
                r ^= r >> 17;
                r ^= r << 5;
                int32_t r1 = (int32_t)(r & 0x03FFFFFFu);
                int32_t r2 = (int32_t)((r >> 6) & 0x03FFFFFFu);
                int32_t dither = (r1 + r2) - 0x03FFFFFF;
                uint32_t s = l_step + (uint32_t)dither;
                uint32_t old_a = a;
                a += s;
                *clkdiv_reg = (a < old_a) ? inc_div : base_div;
            }
        }
        loc_rand_state = r;
        loc_acc1 = a;
        return;
    }

    
    loc_rand_state ^= loc_rand_state << 13; 
    loc_rand_state ^= loc_rand_state >> 17;  
    loc_rand_state ^= loc_rand_state << 5;  
  
    int32_t r_bits = (int32_t)(loc_rand_state & 0x0Fu);  
    uint32_t step = l_step + (uint32_t)((r_bits << 1) - 15);  
  
    int32_t total_correction = 0;  
  
    if (l_dmask == 0u) {  
        uint32_t old_acc = loc_acc1;  
        loc_acc1 += step;  
        total_correction = (loc_acc1 < old_acc);  
    } else {  
        uint32_t carry1 = __builtin_add_overflow(loc_acc1, step,  
                                                 &loc_acc1) ? 1u : 0u;  
        uint32_t carry2 = __builtin_add_overflow(loc_acc2, loc_acc1,  
                                                 &loc_acc2) ? 1u : 0u;  
        total_correction = (int32_t)carry1 + (int32_t)carry2 -  
                           (int32_t)loc_m2_carry_prev;  
        loc_m2_carry_prev = carry2;  
    }  
  
    int32_t current_frac = l_frac + total_correction;  
    int32_t current_int  = l_int;  
  
    if (l_dmask != 0u) {  
        uint32_t r1 = (loc_rand_state >> 8)  & l_dmask;  
        uint32_t r2 = (loc_rand_state >> 16) & l_dmask;  
        current_frac += (int32_t)(r1 + r2) - (int32_t)l_dmask;  
    }  
  
    current_int  += (current_frac >> 8);  
    current_frac &= 0xFF;  
  
    *clkdiv_reg = ((uint32_t)current_int << 16) |  
                  ((uint32_t)current_frac << 8);  
}  
  
// ----------------------------------------------------------------------------  
// Метрика кандидата автотюна  
// ----------------------------------------------------------------------------  
static uint32_t pdds_step_min_dist_to_k8(uint32_t step) {  
    uint32_t best = (1u << 28);  
    for (uint32_t k = 0; k < 8; k++) {  
        uint32_t a = k << 29;  
        uint32_t d = step - a;  
        if (d > 0x80000000u) d = 0u - d;  
        if (d < best) best = d;  
    }  
    // Для цифрового пути (pdds_cw_mode == false) дополнительно отсекаем якоря 1/3, 2/3, 2/7, 5/7
    // с расширенной зоной отталкивания, не затрагивая метрику телеграфного пути.
    if (!pdds_cw_mode) {
        static const uint32_t DIGI_ANCHORS[4] = {
            0x55555555u, 0xAAAAAAABu, // 1/3, 2/3
            0x49249249u, 0xB6DB6DB7u  // 2/7, 5/7
        };
        for (int i = 0; i < 4; i++) {
            uint32_t d = step - DIGI_ANCHORS[i];
            if (d > 0x80000000u) d = 0u - d;
            d >>= 1; // удваиваем эффективный пояс вокруг 1/3 и 2/7 для многотоновых сеток
            if (d < best) best = d;
        }
    }

    return best;  
}  
  
static uint64_t pdds_frac_spur_power_pen(uint16_t pio_int, uint8_t pio_frac) {  
    if (pio_frac == 0) return 0;  
    uint64_t D_x256 = (uint64_t)pio_int * 256ULL + pio_frac;  
    uint64_t A      = (uint64_t)pio_frac * (256u - pio_frac);  
    return ((uint64_t)A << 46) / (D_x256 * D_x256);  
}  
  
static uint64_t pdds_frac_spur_min_off_hz(uint16_t pio_int, uint8_t pio_frac,  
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
  
static float pdds_frac_spur_level_db(uint16_t pio_int, uint8_t pio_frac) {  
    if (pio_frac == 0 || pio_int == 0) return -999.0f;  
    float D  = (float)pio_int + (float)pio_frac / 256.0f;  
    float f  = (float)pio_frac;  
    float p2 = f * (256.0f - f);  
    float lvl = 10.0f * log10f(p2 / (32.0f * 9.8696f * D * D));  
    return lvl - 21.0f;  
}  
  
static PddsToneParams pdds_calc_params_mhz(uint64_t clk_sys_hz,  
                                           uint64_t mhz_target) {  
    if (mhz_target < 100000ULL)   mhz_target = 100000ULL;  
    if (mhz_target > 94500000000ULL) mhz_target = 94500000000ULL;  
  
    uint64_t vfo_denom = mhz_target * 2ULL;  
  
    uint64_t pio_div_fixed8 = ((clk_sys_hz * 256ULL) * 1000ULL) / vfo_denom;  
    uint8_t  frac8 = (uint8_t)(pio_div_fixed8 & 0xFFu);  
  
    PddsToneParams params;  
    params.pio_int  = pio_div_fixed8 >> 8;  
    params.pio_frac = frac8;  
    params.target_freq_chz = (uint32_t)(mhz_target / 10ULL);  
  
    // НЕ маскируем pio_int<2 — возвращаем невалидные параметры,
    // солвер отбросит кандидата (test.pio_int < 2 → continue).
    // Принудительное pio_int=2 искажало частоту.
    if (params.pio_int >= 2) {
        uint64_t clk_sys_rem   = ((clk_sys_hz * 256ULL) * 1000ULL) % vfo_denom;
        uint64_t intermediate  = (clk_sys_rem << 16) / vfo_denom;
        uint64_t remainder_low = (clk_sys_rem << 16) % vfo_denom;
        params.dds_step = (uint32_t)((intermediate << 16) +
                                   ((remainder_low << 16) / vfo_denom));
        if (params.dds_step != 0) params.dds_step |= 1u;
    } else {
        params.pio_frac = 0;
        params.dds_step = 0;
    }
  
    return params;  
}  
  
static uint64_t pdds_pll_metric_verbose(uint64_t clk_sys_hz, uint64_t target_mhz,  
                                        PddsMetricBreakdown *b, PddsToneParams *out) {  
    PddsToneParams test = pdds_calc_params_mhz(clk_sys_hz, target_mhz);  
    if (out) *out = test;  
  
    memset(b, 0, sizeof(PddsMetricBreakdown));  
    b->frac = test.pio_frac;  
    b->raw_step = test.dds_step;  
  
    if (test.pio_frac == 0 && test.dds_step == 0) return 0;  
  
    uint64_t spur_off = pdds_frac_spur_min_off_hz(test.pio_int, test.pio_frac,  
                                                  clk_sys_hz);  
    b->spur_power_pen = pdds_frac_spur_power_pen(test.pio_int, test.pio_frac);  
    if (spur_off != UINT64_MAX && spur_off < PDDS_SPUR_HORIZON_HZ) {  
        uint64_t prox   = PDDS_SPUR_HORIZON_HZ - spur_off;  
        uint64_t prox_q = prox / 1024ULL;  
        b->spur_power_pen += (prox_q * prox_q * prox_q) << 4;  
    }  
    b->total_metric += b->spur_power_pen;  
  
    if (test.pio_frac == 0) {    
        uint64_t act = (test.dds_step <= (0xFFFFFFFFu - test.dds_step))    
                    ? (uint64_t)test.dds_step    
                    : (0xFFFFFFFFu - (uint64_t)test.dds_step);    
        // На низких частотах frac=0+dds_step — лучший кандидат (swing→0):    
        // оставляем только штраф за величину остатка, без запретного 2^36.    
        uint64_t f0_pen = (target_mhz / 1000ULL <= PDDS_FRAC0_OK_MAX_HZ)    
                          ? 0 : (1ULL << 36);    
        b->total_metric += (act >> 4) + f0_pen;    
    }
  
    {  
        uint32_t f = test.pio_frac;  
        uint32_t ctz = (f == 0) ? 8 : (uint32_t)__builtin_ctz(f);  
        b->ctz_val = ctz;  
        if (ctz >= 5) {  
            b->ctz_penalty = (1ULL << (ctz + 26)) + (1ULL << 33);  
        }  
        b->total_metric += b->ctz_penalty;  
    }  
  
    {    
        const uint64_t DEN_REF = 400000000ULL * 55ULL;    
        uint64_t dens = clk_sys_hz * (uint64_t)test.pio_int;    
        b->clk_penalty = (dens < DEN_REF)    
            ? ((DEN_REF - dens) * (1ULL << 30)) / DEN_REF : 0;    
        b->total_metric += b->clk_penalty;    
    }    
  
    // Штраф за грубый шаг дизера: swing = clk/(2·256·D²) Гц на frac-LSB.  
    if (target_mhz / 1000ULL <= PDDS_FRAC0_OK_MAX_HZ &&  
        test.dds_step != 0u) {  
        double D = (double)test.pio_int + (double)test.pio_frac / 256.0;  
        if (D > 0.0) {  
            double swing = (double)clk_sys_hz / (2.0 * 256.0 * D * D);  
            if (swing > (double)PDDS_SWING_WARN_HZ) {  
                double over = swing / (double)PDDS_SWING_WARN_HZ;  
                if (over > 64.0) over = 64.0; // защита от доминирования над остальной метрикой
                uint32_t shift_w = pdds_cw_mode ? 20u : 24u;
                b->total_metric += (uint64_t)(over * over) << shift_w;  
            }  
        }  
    }  
  
    if (test.dds_step != 0) { 
        uint32_t dist_k8 = pdds_step_min_dist_to_k8(test.dds_step);  
        b->center_dist = dist_k8;  
        if (dist_k8 < PDDS_K8_BELT) {  
            uint64_t deficit = (uint64_t)(PDDS_K8_BELT - dist_k8);  
            b->mash_penalty = (deficit * deficit) >> 14;  
        }  
        b->total_metric += b->mash_penalty;  
    }  
  
    if (test.pio_int < 4) {  
        b->int_penalty = PDDS_INT_PENALTY;  
        b->total_metric += b->int_penalty;  
    }  
  
    if (test.pio_frac != 0 && test.pio_int != 0) {  
        float lvl_db = pdds_frac_spur_level_db(test.pio_int, test.pio_frac);  
        if (lvl_db > -30.0f) {  
            float over = lvl_db + 30.0f;  
            uint64_t base = (uint64_t)(over * over) << 22;  
            float kdist;  
            if      (spur_off == UINT64_MAX)           kdist = 1.0f;  
            else if (spur_off >= PDDS_SPUR_HORIZON_HZ) kdist = 0.1f;  
            else kdist = 1.0f - 0.9f * ((float)spur_off /  
                                        (float)PDDS_SPUR_HORIZON_HZ);  
            uint64_t pen = (uint64_t)((double)base * kdist);  
            b->spur_power_pen += pen;  
            b->total_metric   += pen;  
        }  
    }  
  
    return b->total_metric;  
}  
  
static uint64_t pdds_pll_metric(uint64_t clk_sys_hz, uint64_t target_mhz,  
                                PddsToneParams *out) {  
    PddsMetricBreakdown b;  
    return pdds_pll_metric_verbose(clk_sys_hz, target_mhz, &b, out);  
}  
  
// ----------------------------------------------------------------------------  
// Автотюн: матричный скан refdiv × fbdiv × (p1,p2)  
// ----------------------------------------------------------------------------  
PddsPllConfig vfo_pdds_find_optimal_pll(unsigned long target_freq_hz,      
                                        unsigned long long max_clk_limit,  
                                        bool allow_clean_snap) {
    if (hw_cfg.debug_flag)  
        Serial.printf("[PDDS] solver v2 (frac0_ok=%d)\n",  
                      (int)(target_freq_hz <= PDDS_FRAC0_OK_MAX_HZ));
    uint64_t crystal_hz = (uint64_t)calibrated_xosc_hz();    
    uint64_t target_mhz = (uint64_t)target_freq_hz * 1000ULL;
  
    uint64_t clk_limit = (max_clk_limit == 0) ? PDDS_CLK_SYS_MAX_HZ  
                                              : max_clk_limit;  
  
    PddsPllConfig best_pll = { 133, 6, 2, 133000000ULL,  
                               (uint32_t)VREG_VOLTAGE_DEFAULT, false, 1 };  
  
    if (target_mhz < 100000ULL)    target_mhz = 100000ULL;  
    if (target_mhz > 94500000000ULL)  target_mhz = 94500000000ULL;  
  
    const uint64_t min_allowed_clk = PDDS_CLK_SYS_MIN_HZ;  
    const uint64_t max_allowed_clk = clk_limit;  
  
    uint64_t min_dds_metric = UINT64_MAX;  
    uint32_t n_arbit = 0;  

    // диагностика: лучший frac=0-кандидат (для отладки выбора на низких f)    
    bool     f0_found  = false;    
    uint64_t f0_clk    = 0;    
    uint64_t f0_metric = UINT64_MAX;    
    uint32_t f0_int    = 0;

    // чистый узел: frac=0 (целый) или frac=128 (полуцелый 1/2) и dds_step=0 —
    // статический тон без дизера. Snap в пределах ±PDDS_SNAP_RANGE.      
    bool          clean_found = false;      
    uint64_t      clean_err   = UINT64_MAX;      
    uint64_t      clean_cost  = UINT64_MAX;
    PddsPllConfig clean_pll   = best_pll;      
    uint64_t      clean_fout  = 0;

    for (uint32_t refdiv = 1; refdiv <= 3; refdiv++) {
        wd_report(WD_CH_MAIN_LOOP);
        uint64_t ref_hz = crystal_hz / refdiv;  
        for (uint32_t p1 = 2; p1 <= 7; p1++) {  
            for (uint32_t p2 = 1; p2 <= 7; p2++) {  
                if (p1 < p2) continue;  
                uint32_t pdiv_total = p1 * p2;  
                for (uint32_t fbdiv = 16; fbdiv <= 320; fbdiv++) {  
                    uint64_t vco_hz = ref_hz * fbdiv;  
                    if (vco_hz < PDDS_PLL_VCO_MIN_HZ) continue;  
                    if (vco_hz > PDDS_PLL_VCO_MAX_HZ) continue;  
  
                    uint64_t clk_sys_hz = vco_hz / (uint64_t)pdiv_total;  
                    if (clk_sys_hz < min_allowed_clk ||  
                        clk_sys_hz > clk_limit) continue;  
  
                    PddsToneParams test;  
                    PddsMetricBreakdown brk;  
                    uint64_t cur_metric =  
                        pdds_pll_metric_verbose(clk_sys_hz, target_mhz,  
                                                &brk, &test);  
                    if (test.pio_int < 2) continue;    
  
                    // чистый узел: целый делитель (2*pi, frac=0) или полуцелый (2*pi+1, frac=128)
                    // f_out = clk / half_div — статический тон без программного дизера.
                    {  
                        uint64_t tgt      = target_mhz / 1000ULL;  
                        uint64_t half_mid = (clk_sys_hz + tgt / 2ULL) / tgt;  
                        for (int64_t hd = (int64_t)half_mid - 2;  
                             hd <= (int64_t)half_mid + 2; hd++) {  
                            if (hd < 4 || hd > 131070) continue;  
                            uint32_t pi    = (uint32_t)(hd >> 1);
                            uint8_t  pf    = (hd & 1) ? 128u : 0u;
                            uint64_t f_out = clk_sys_hz / (uint64_t)hd;  
                            uint64_t err     = (f_out > tgt) ? f_out - tgt  
                                                             : tgt - f_out;  
                            uint64_t low_pen = (clk_sys_hz < 180000000ULL) ? 4ULL : 0ULL;
                            uint64_t cost    = err + (pf ? 10ULL : 0ULL) + low_pen;
                            if (cost < clean_cost) {  

                                clean_cost            = cost;
                                clean_err             = err;  
                                clean_found           = true;  
                                clean_fout            = f_out;  
                                pdds_clean_snap_int_d = pi;  
                                pdds_clean_snap_frac  = pf;
                                clean_pll.fbdiv       = fbdiv;  
                                clean_pll.p1          = p1;  
                                clean_pll.p2          = p2;  
                                clean_pll.refdiv      = refdiv;  
                                clean_pll.clk_sys_hz  = clk_sys_hz;  
                                clean_pll.vsel        = (uint32_t)pdds_vsel_for(clk_sys_hz);  
                                clean_pll.is_oc       = (clk_sys_hz > PDDS_CLK_SYS_NOMINAL_HZ);  
                            }  
                        }  
                    }
    
                    {  
                        uint64_t f_out_hz = target_mhz / 1000ULL;  
                        uint64_t prod_max = (max_allowed_clk * max_allowed_clk) /  
                                            (2ULL * f_out_hz);  
                        uint64_t gate = 4000000000ULL;  
                        uint64_t cap  = (prod_max * 8ULL) / 10ULL;   // 0.9 -> 0.8  
                        if (gate > cap) gate = cap;  

                        if (test.pio_int < 4 &&  
                            clk_sys_hz * (uint64_t)test.pio_int < gate) continue;  
                    }
  
                    uint64_t spur_off_hz =  
                        pdds_frac_spur_min_off_hz(test.pio_int, test.pio_frac,  
                                                  clk_sys_hz);  
                    bool simple_frac = false;  
                    if (test.pio_frac != 0u &&  
                        test.pio_int <= PDDS_SIMPLE_FRAC_INT_MAX) {  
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
                        ((spur_off_hz < PDDS_SPUR_MIN_OFFSET_HZ) || simple_frac);

                    n_arbit++;
  
                    uint64_t arb_metric = cur_metric;
                    if (frac_forbidden) arb_metric += (1ULL << 40);

                    // Для цифровых мод (!pdds_cw_mode) мягко отодвигаем дробные спуры
                    // дальше 1.5 МГц (НЧ) и 2.5 МГц (ВЧ 20 м) без бинарного запрета сетки.
                    if (!pdds_cw_mode && test.pio_frac != 0u && spur_off_hz != UINT64_MAX) {
                        uint64_t target_off = (target_freq_hz > 10000000UL) ? 2500000ULL : 1500000ULL;
                        if (spur_off_hz < target_off) {
                            uint64_t def_khz = (target_off - spur_off_hz) / 1000ULL;
                            arb_metric += (def_khz * def_khz) << 12;
                        }
                    }

                    if (test.pio_frac == 0u && test.dds_step != 0u &&    
                        target_freq_hz > PDDS_FRAC0_OK_MAX_HZ)    
                        arb_metric += (1ULL << 42); 

                    if (test.pio_frac == 0u && arb_metric < f0_metric) {    
                        f0_found  = true;    
                        f0_metric = arb_metric;    
                        f0_clk    = clk_sys_hz;    
                        f0_int    = test.pio_int;    
                    }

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
                        best_pll.vsel       = (uint32_t)pdds_vsel_for(clk_sys_hz);  
                        best_pll.is_oc      = (clk_sys_hz > PDDS_CLK_SYS_NOMINAL_HZ);  
                    }  
                }  
            }  
        }  
    }  

    // Ближайший чистый узел — печатаем ДО fallback n_arbit==0:  
    // на ВЧ gate-фильтр может обнулить арбитражную сетку, и ранний  
    // return обрезал бы диагностику (именно это было на 28.4 МГц).  
    if (hw_cfg.debug_flag) {  
        uint64_t tgt = target_mhz / 1000ULL;  
        if (clean_found) {  
            Serial.printf("[PDDS] clean-node: f=%llu int=%lu err=%c%llu Hz clk=%llu\n",  
                          (unsigned long long)clean_fout,  
                          (unsigned long)pdds_clean_snap_int_d,  
                          (clean_fout >= tgt) ? '+' : '-',  
                          (unsigned long long)clean_err,  
                          (unsigned long long)clean_pll.clk_sys_hz);  
        } else {  
            Serial.printf("[PDDS] clean-node: none in pll grid\n");  
        }  
    }

    // Snap на чистый узел — ДО fallback n_arbit==0: на ВЧ gate-фильтр  
    // обнуляет арбитражную сетку, и ранний return обрезал бы snap.  
    // Порог из SET.TXT [PDDS_SNAP_RANGE], кламп — страховка от мусора.  
    const uint64_t snap_range =  
        (uint64_t)constrain((int)hw_cfg.pdds_snap_range_hz, 0, 5000);  
    if (allow_clean_snap && clean_found && clean_err <= snap_range) {

        if (hw_cfg.debug_flag)  
            Serial.printf("[PDDS] clean-snap: clk=%llu -> f=%llu err=%llu Hz\n",  
                          (unsigned long long)clean_pll.clk_sys_hz,  
                          (unsigned long long)clean_fout,  
                          (unsigned long long)clean_err);
        pdds_clean_snap_fout_hz = clean_fout;  
        return clean_pll;  
    }  
    pdds_clean_snap_fout_hz = 0;

    if (n_arbit == 0) {  
        uint64_t best_fb_clk = 0;  
        PddsPllConfig fb_pll = best_pll;  
        for (uint32_t refdiv = 1; refdiv <= 3; refdiv++) {  
            uint64_t ref_hz = crystal_hz / refdiv;  
            for (uint32_t p1 = 2; p1 <= 7; p1++) {  
                for (uint32_t p2 = 1; p2 <= 7; p2++) {  
                    if (p1 < p2) continue;  
                    uint32_t pdiv_total = p1 * p2;  
                    for (uint32_t fbdiv = 16; fbdiv <= 320; fbdiv++) {  
                        uint64_t vco_hz = ref_hz * fbdiv;  
                        if (vco_hz < PDDS_PLL_VCO_MIN_HZ) continue;  
                        if (vco_hz > PDDS_PLL_VCO_MAX_HZ) continue;  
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
                            fb_pll.vsel       = (uint32_t)pdds_vsel_for(clk_sys_hz);  
                            fb_pll.is_oc      = (clk_sys_hz > PDDS_CLK_SYS_NOMINAL_HZ);  
                        }  
                    }  
                }  
            }  
        }  
        return (best_fb_clk > 0) ? fb_pll : best_pll;  
    }  

    if (hw_cfg.debug_flag)  
        Serial.printf("[PDDS] frac0: found=%d clk=%llu int=%lu metric=%llu | best clk=%llu metric=%llu\n",  
                      (int)f0_found, (unsigned long long)f0_clk,  
                      (unsigned long)f0_int, (unsigned long long)f0_metric,  
                      (unsigned long long)best_pll.clk_sys_hz,  
                      (unsigned long long)min_dds_metric);
    
    return best_pll;    
}
  
// ----------------------------------------------------------------------------  
// Таблица тонов  
// ----------------------------------------------------------------------------  
static void pdds_rebuild_tone_table(uint64_t base_mhz, uint64_t step_mhz) {  
    for (int i = 0; i < PDDS_TONES_COUNT; i++) {  
        uint64_t tone_mhz = base_mhz + ((uint64_t)i * step_mhz);  
        pdds_tones[i] = pdds_calc_params_mhz(pdds_current_clk_sys_hz, tone_mhz);  
    }  
    pdds_active_tone = PDDS_TONE_NONE;  
}  
  
// ----------------------------------------------------------------------------  
// Инициализация: автотюн pll_sys + PIO SM на hw_cfg.pin_freq_out + сетка  
// ----------------------------------------------------------------------------  
bool vfo_pdds_init(unsigned long base_freq_hz, double step_hz,
                   bool allow_clean_snap) {
    uint64_t base_mHz = (uint64_t)base_freq_hz * 1000ULL;
    uint64_t step_mHz = (uint64_t)(step_hz * 1000.0 + 0.5);

    return vfo_pdds_init_mhz(base_mHz, step_mHz, allow_clean_snap);
}

static bool vfo_pdds_init_mhz(uint64_t base_mHz,
                              uint64_t step_mHz,
                              bool allow_clean_snap) {
    pdds_inited = false;
    uint32_t base_freq_hz = (uint32_t)((base_mHz + 500ULL) / 1000ULL);
    bool parked = core_sync_park_core1(0);  
    if (!parked) {
        Serial.println(F("[PDDS] init: Core 1 не припаркован — abort"));
        pdds_running = false;
        pdds_active_tone = PDDS_TONE_NONE;
        return false;
    }
  
    uint8_t pin = (uint8_t)hw_cfg.pin_freq_out;  
  
    if (pdds_sm >= 0) {  
        pio_sm_set_enabled(pdds_pio, pdds_sm, false);  
        // Освободить СТАРЫЙ пин (если был), а не текущий hw_cfg
        if (pdds_active_pin < 30) {
            pio_sm_set_consecutive_pindirs(pdds_pio, pdds_sm, pdds_active_pin, 1, false);
            gpio_pull_down(pdds_active_pin);
        }
    }
    pdds_active_pin = pin;   // запомнить новый
  
    pdds_active_tone = PDDS_TONE_NONE;  
    pdds_xorshift_state = PDDS_RAND_SEED_INIT + time_us_32();  
  
    if (pdds_spin_lock == nullptr) {  
        int lock_id = spin_lock_claim_unused(true);  
        pdds_spin_lock = spin_lock_init(lock_id);  
    }  
  
    PddsPllConfig target_pll =      
        vfo_pdds_find_optimal_pll(base_freq_hz, PDDS_CLK_SYS_MAX_HZ,  
                                  allow_clean_snap);
  
    uint32_t selected_vsel = target_pll.vsel;  
    if (selected_vsel == 0 || selected_vsel < (uint32_t)VREG_VOLTAGE_1_10) {  
        selected_vsel = (target_pll.clk_sys_hz > PDDS_CLK_SYS_NOMINAL_HZ)  
                        ? (uint32_t)pdds_vsel_for(target_pll.clk_sys_hz)  
                        : (uint32_t)VREG_VOLTAGE_DEFAULT;  
    }  
  
    if (target_pll.clk_sys_hz != pdds_current_clk_sys_hz) {    
        bool clk_ok = pdds_set_clk_sys(target_pll, selected_vsel);
        if (!clk_ok || pdds_current_clk_sys_hz != target_pll.clk_sys_hz) {    
            Serial.printf("[PDDS] clk_sys mismatch: want=%llu got=%llu — init fail\n",    
                          (unsigned long long)target_pll.clk_sys_hz,    
                          (unsigned long long)pdds_current_clk_sys_hz);    
            if (parked) core_sync_unpark_core1();    
            return false;    
        }    
    }
    pdds_clk_boosted = (target_pll.clk_sys_hz != pdds_pll_nominal.clk_sys_hz);  
  
    if (!pdds_pio_loaded) {    
        int off = pio_add_program(pdds_pio, &pdds_pio_square_program);    
        if (off < 0) {    
            if (parked) core_sync_unpark_core1();    
            return false;    
        }  
        pdds_pio_offset = (unsigned int)off;  
        pdds_pio_loaded = true;  
    }  
    if (pdds_sm < 0) {    
        pdds_sm = pio_claim_unused_sm(pdds_pio, false);    
        if (pdds_sm < 0) {    
            if (parked) core_sync_unpark_core1();    
            return false;    
        }    
    }
    pio_sm_config c = pio_get_default_sm_config();  
    sm_config_set_wrap(&c, pdds_pio_offset + 0, pdds_pio_offset + 1);  
    sm_config_set_set_pins(&c, pin, 1);  
    pio_gpio_init(pdds_pio, pin);  
    pio_sm_set_consecutive_pindirs(pdds_pio, pdds_sm, pin, 1, true);  
    pio_sm_init(pdds_pio, pdds_sm, pdds_pio_offset, &c);  
    pio_sm_set_enabled(pdds_pio, pdds_sm, true);  
  
    // Сохраняем исходную точность сетки в мГц.
    // Если солвер выбрал clean-snap, заменяем только базовую частоту.
    bool clean_snapped = (pdds_clean_snap_fout_hz != 0);

    pdds_base_mhz = clean_snapped
                ? pdds_clean_snap_fout_hz * 1000ULL
                : base_mHz;

    pdds_step_mhz = step_mHz;

    pdds_clean_snap_fout_hz = 0;

    pdds_rebuild_tone_table(pdds_base_mhz, pdds_step_mhz);    
    if (clean_snapped && pdds_clean_snap_int_d >= 2) {  
        // Чистый узел: clkdiv = int_d.0 или int_d.128 напрямую —
        // f_out = clk/(2·int_d + frac/128) точно и без дизера.  
        pdds_tones[0].pio_int  = (uint16_t)pdds_clean_snap_int_d;  
        pdds_tones[0].pio_frac = pdds_clean_snap_frac;  
        pdds_tones[0].dds_step = 0;  
        pdds_clean_snap_int_d  = 0;  
        pdds_clean_snap_frac   = 0;
    }
    vfo_pdds_set_tone_instant(0);  
    vfo_pdds_dither_reset();  
  
    pdds_tone_changed = true;  
    pdds_inited = true;  
    if (parked) core_sync_unpark_core1();  
    return true;
}  
  
// ----------------------------------------------------------------------------  
// Мгновенная смена тона (FSK): фазово-непрерывно  
// ----------------------------------------------------------------------------  
void __not_in_flash_func(vfo_pdds_set_tone_instant)(uint8_t tone_index) {  
    if (tone_index >= PDDS_TONES_COUNT) return;  
    if (tone_index == pdds_active_tone) return;  
    if (pdds_spin_lock == nullptr) return;  
  
    uint32_t save = spin_lock_blocking(pdds_spin_lock);  
    pdds_target_pio_int  = pdds_tones[tone_index].pio_int;  
    pdds_target_pio_frac = pdds_tones[tone_index].pio_frac;  
    pdds_step            = pdds_tones[tone_index].dds_step;  
  
    if (pdds_narrowband_mode || pdds_step == 0u) {  
        // clean-узел (step=0): RPDF тоже глушим
        pdds_frac_dither_mask = 0x00u;  
    } else if (pdds_target_pio_frac == 0) {  
        // frac=0: точная подстройка идёт через dds_step, дизер frac  
        // только гуляет несущую на ±(mask × swing) — грязный сигнал.  
        pdds_frac_dither_mask = 0x00u;  
    } else if (pdds_target_pio_int >= 38) {      
        pdds_frac_dither_mask = 0x03u;      
    } else if (pdds_target_pio_int >= 19) {      
        pdds_frac_dither_mask = 0x01u;      
    } else {      
        pdds_frac_dither_mask = 0x00u;      
    }
  
    pdds_tone_changed = true;  
    spin_unlock(pdds_spin_lock, save);  
  
    pdds_active_tone = tone_index;  
}  
  
void __not_in_flash_func(vfo_pdds_dither_reset)(void) {  
    if (pdds_spin_lock == nullptr) return;  
    uint32_t save = spin_lock_blocking(pdds_spin_lock);  
    pdds_dither_reset_pending = true;  
    spin_unlock(pdds_spin_lock, save);  
}  
  
void __not_in_flash_func(vfo_pdds_operation_set)(bool key_down) {    
    if (pdds_sm < 0) { pdds_running = false; return; }    
    uint8_t pin = pdds_active_pin;
    if (pin >= 30) { pdds_running = false; return; }
    if (key_down) {  
        gpio_disable_pulls(pin);
    }  
    pio_sm_set_consecutive_pindirs(pdds_pio, pdds_sm, pin, 1, key_down);  
    if (!key_down) {  
        gpio_pull_down(pin);
    }  
    pdds_running = key_down;    
}
  
void vfo_pdds_set_narrowband(bool on) {  
    if (pdds_spin_lock == nullptr) { pdds_narrowband_mode = on ? 1u : 0u; return; }  
    uint32_t save = spin_lock_blocking(pdds_spin_lock);  
    pdds_narrowband_mode = on ? 1u : 0u;  
    // Пересчитать dmask для активного тона — иначе narrowband не применится
    // до следующей смены тона (vfo_pdds_set_tone_instant).
    if (pdds_active_tone < PDDS_TONES_COUNT) {
        uint32_t pi = pdds_tones[pdds_active_tone].pio_int;
        uint32_t pf = pdds_tones[pdds_active_tone].pio_frac;
        uint32_t ps = pdds_tones[pdds_active_tone].dds_step;
        if (pdds_narrowband_mode || ps == 0u) {
            pdds_frac_dither_mask = 0x00u;
        } else if (pf == 0u) {
            pdds_frac_dither_mask = 0x00u;
        } else if (pi >= 38) {
            pdds_frac_dither_mask = 0x03u;
        } else if (pi >= 19) {
            pdds_frac_dither_mask = 0x01u;
        } else {
            pdds_frac_dither_mask = 0x00u;
        }


    }
    pdds_tone_changed = true;   // Core 1 применит новый dmask
    spin_unlock(pdds_spin_lock, save);  
}  
  
// ----------------------------------------------------------------------------  
// Boost: разгон под частоту / возврат на номинал  
// ----------------------------------------------------------------------------  
void vfo_pdds_clk_boost_enter(unsigned int target_freq_hz) {  
    if (target_freq_hz == 0) {  
        pdds_clk_boosted = true;  
        return;  
    }  
  
    // boost вызывается вне контекста сетки — snap не разрешаем      
    PddsPllConfig opt = vfo_pdds_find_optimal_pll(target_freq_hz,  
                                                PDDS_CLK_SYS_MAX_HZ, false);
  
    uint64_t target_mhz = (uint64_t)target_freq_hz * 1000ULL;  
    PddsToneParams dummy;  
    uint64_t metric_opt = pdds_pll_metric(opt.clk_sys_hz, target_mhz, &dummy);  
    uint64_t metric_cur = pdds_pll_metric(pdds_current_clk_sys_hz, target_mhz, &dummy);  
  
    if (metric_opt >= metric_cur || opt.clk_sys_hz == pdds_current_clk_sys_hz) {  
        pdds_base_mhz = (uint64_t)target_freq_hz * 1000ULL;  
        pdds_rebuild_tone_table(pdds_base_mhz, pdds_step_mhz);  
        vfo_pdds_set_tone_instant(0);  
        busy_wait_us(10);  
        pdds_clk_boosted = true;  
        return;  
    }  
  
    bool parked = core_sync_park_core1(0);  
    if (!parked) {
        Serial.println(F("[PDDS] boost: Core 1 не припаркован — abort"));
        return;
    }
  
    uint32_t vsel = opt.vsel;  
    if (vsel == 0 || vsel < (uint32_t)VREG_VOLTAGE_1_10) {  
        vsel = (uint32_t)pdds_vsel_for(opt.clk_sys_hz);  
    }  
    bool clk_ok = pdds_set_clk_sys(opt, vsel);
    if (!clk_ok) {
        Serial.println(F("[PDDS] boost: set_clk_sys fail — abort"));
        if (parked) core_sync_unpark_core1();
        return;   // не выставляем pdds_clk_boosted
    }
    pdds_rebuild_tone_table(pdds_base_mhz, pdds_step_mhz);  
    vfo_pdds_set_tone_instant(0);  
    pdds_tone_changed = true;  
    if (parked) core_sync_unpark_core1();  
    pdds_clk_boosted = true;  
}  
  
void vfo_pdds_clk_boost_exit(void) {      
    if (!pdds_clk_boosted) return;  
    bool parked = core_sync_park_core1(0);    
    if (!parked) {
        Serial.println(F("[PDDS] boost_exit: Core 1 не припаркован — abort"));
        return;
    }
    if (!pdds_set_clk_sys(pdds_pll_nominal, VREG_VOLTAGE_DEFAULT)) {
        Serial.println(F("[PDDS] boost_exit: set_clk_sys fail"));
        if (parked) core_sync_unpark_core1();
        return;   // pdds_clk_boosted остаётся true — следующая попытка
    }
    if (pdds_inited) {   // сетка жива — перестраиваем под номинальный clk;    
                         // после release таблица мертва, не трогаем    
        pdds_rebuild_tone_table(pdds_base_mhz, pdds_step_mhz);    
        vfo_pdds_set_tone_instant(0);    
        vfo_pdds_dither_reset();    
    }    
    if (parked) core_sync_unpark_core1();    
    
    pdds_clk_boosted = false;    
}  
  
// ----------------------------------------------------------------------------  
// Release: SM off + running=false (аналог vfo_dds_release)  
// ----------------------------------------------------------------------------  
void vfo_pdds_release(void) {        
    bool parked = core_sync_park_core1(0);   // poll на Core1 пишет clkdiv —    
                                           // не трогаем SM под ним    
    if (!parked) {
        Serial.println(F("[PDDS] release: Core 1 не припаркован — abort"));
        // Всё равно остановить SM и пин — иначе меандр в эфире
        if (pdds_sm >= 0) {
            pio_sm_set_enabled(pdds_pio, pdds_sm, false);
            if (pdds_active_pin < 30) {
                pio_sm_set_consecutive_pindirs(pdds_pio, pdds_sm, pdds_active_pin, 1, false);
                gpio_pull_down(pdds_active_pin);
            }
        }
        pdds_running = false;
        pdds_inited = false;
        pdds_active_tone = PDDS_TONE_NONE;
        return;
    }
    if (pdds_sm >= 0) {        
        pio_sm_set_enabled(pdds_pio, pdds_sm, false);   // SM стоп — дизер замолкает      
        if (pdds_active_pin < 30) {
            pio_sm_set_consecutive_pindirs(pdds_pio, pdds_sm, pdds_active_pin, 1, false);        
            gpio_pull_down(pdds_active_pin);   // Hi-Z + ноль после TX      
        }
    }        
    pdds_running     = false;        
    pdds_inited      = false;   
    pdds_active_tone = PDDS_TONE_NONE;    
    if (parked) core_sync_unpark_core1();    
}
  
// ----------------------------------------------------------------------------  
// Диагностика  
// ----------------------------------------------------------------------------  
bool     vfo_pdds_running(void)         { return pdds_running; }  
  
// ============================================================================  
// VfoEngine-обёртка  
// ============================================================================  
static double pdds_dither_swing_hz(uint8_t tone_index) {    
    const PddsToneParams& t = pdds_tones[tone_index];    
    if (t.dds_step == 0) return 0.0;    // качания нет только без дизера
    double D = (double)t.pio_int + (double)t.pio_frac / 256.0 +    
               (double)t.dds_step / (256.0 * 4294967296.0);    
    if (D <= 0.0) return 0.0;    
    double f0 = (double)pdds_current_clk_sys_hz / (2.0 * D);    
    double f1 = (double)pdds_current_clk_sys_hz / (2.0 * (D + 1.0 / 256.0));    
    return f0 - f1;    
}
  
static bool pdds_eng_init(void) {  
    return true;   // PIO/спинлок лениво поднимаются в prepare_grid  
}  
  
static bool pdds_eng_prepare_grid(uint64_t base_mHz, uint64_t step_mHz, uint8_t ntones,
                                  bool allow_snap) {
  
    // Кэш сеток: секвенсор вызывает prepare_grid на каждый сегмент
    static uint64_t c_base = 0, c_step = 0, c_clk = 0;    
    static uint8_t  c_nt   = 0xFF;  
    static bool     c_snap = false;  
    bool ok = true;    
    // c_clk: boost_exit возвращает pll_sys на номинал;  
    // c_snap: CAR-сегмент (allow_snap=false) не должен попадать  
    // на кэш-хит от snap'нутой сетки — иначе несущая уедет на узел.  
    if (!(pdds_inited && c_base == base_mHz && c_step == step_mHz &&    
          c_nt == ntones && c_clk == pdds_current_clk_sys_hz &&  
          c_snap == allow_snap)) {    
            ok = vfo_pdds_init_mhz(
                base_mHz,
                step_mHz,
                ntones == 1 && allow_snap && hw_cfg.pdds_clean_snap
            );
        if (ok) { c_base = base_mHz; c_step = step_mHz; c_nt = ntones;    
                  c_clk = pdds_current_clk_sys_hz; c_snap = allow_snap; }  
        } else {    
            vfo_pdds_set_tone_instant(0);    
    }
    if (hw_cfg.debug_flag) {
    Serial.printf("[PDDS] init: pin=%d base=%llu.%03llu Hz step=%llu.%03llu Hz inited=%u clk_sys=%llu\n",
                (int)hw_cfg.pin_freq_out,
                (unsigned long long)(base_mHz / 1000ULL),
                (unsigned long long)(base_mHz % 1000ULL),
                (unsigned long long)(step_mHz / 1000ULL),
                (unsigned long long)(step_mHz % 1000ULL),
                (unsigned)pdds_inited,
                (unsigned long long)pdds_current_clk_sys_hz);
        for (uint8_t i = 0; i < ntones && i < PDDS_TONES_COUNT; i++) {
        const PddsToneParams& t = pdds_tones[i];      
        uint32_t dm;
        if (pdds_narrowband_mode || t.dds_step == 0u) dm = 0x00u;
        else if (t.pio_frac == 0u)                     dm = 0x00u;
        else if (t.pio_int >= 38)                      dm = 0x03u;
        else if (t.pio_int >= 19)                      dm = 0x01u;
        else                                           dm = 0x00u;

        Serial.printf("[PDDS] tone%u: int=%u frac=%u step=%lu dmask=%lu swing=%lu Hz/frac\n",  
                      i, (unsigned)t.pio_int, (unsigned)t.pio_frac,  
                      (unsigned long)t.dds_step,  
                      (unsigned long)dm,  
                      (unsigned long)pdds_dither_swing_hz(i));
        }      
    }
    // Фактическая несущая tone0: при clean-snap отличается от запрошенной      
    // (f_out = clk/(2·int_d) точно, без усечения до целых Гц).      
    {  
        // Фактическая несущая tone0 в мГц — целочисленно, без %f  
        // (printf в Arduino-Pico собран без float).  
        const PddsToneParams& t = pdds_tones[0];    
        // D в Q32: int<<32 | frac<<24 | step>>8  
        // (D = int + frac/256 + step/(256·2^32);  
        //  D·2^32 = int·2^32 + frac·2^24 + step/256)  
        uint64_t D_q32 = ((uint64_t)t.pio_int << 32) |  
                         ((uint64_t)t.pio_frac << 24) |  
                         ((uint64_t)t.dds_step >> 8);
        if (D_q32 > 0) {    
            // f_hz = clk/(2·D) = clk·2^31 / D_q32    
            // clk·2^31 ≤ 390e6·2.1e9 ≈ 8.4e17 — влезает в uint64    
            uint64_t num   = pdds_current_clk_sys_hz << 31;    
            uint64_t f_hz  = num / D_q32;    
            uint64_t rem   = num % D_q32;    
            uint64_t f_mhz = rem * 1000ULL / D_q32;   // дробная часть в мГц    
            Serial.printf("[PDDS] actual: %llu.%03llu Hz\n",    
                          (unsigned long long)f_hz,    
                          (unsigned long long)f_mhz);    
        }
    }
    return ok && pdds_inited;
}  
  
static bool pdds_eng_start(void) {    
    vfo_pdds_operation_set(true);    
    return pdds_inited;    
}
  
static void pdds_eng_stop(void) {  
    vfo_pdds_operation_set(false);  
}  
  
static bool pdds_eng_set_tone(uint8_t idx) {  
    if (idx >= PDDS_TONES_COUNT) return false;  
    vfo_pdds_set_tone_instant(idx);  
    return true;  
}  
  
static void pdds_eng_poll(void) { /* дизер в vfo_pdds_poll() на Core 1 */ }  
  
static bool pdds_eng_is_ready(void) { return pdds_inited; }  
  
static uint64_t pdds_eng_actual_mHz(void) {  
    const PddsToneParams& t = pdds_tones[0];  
    double D = (double)t.pio_int + (double)t.pio_frac / 256.0 +  
               (double)t.dds_step / (256.0 * 4294967296.0);  
    if (D <= 0.0) return 0;  
    return (uint64_t)((double)pdds_current_clk_sys_hz / (2.0 * D) * 1000.0);  
}  
  
static const VfoEngine s_pdds_engine = {  
    pdds_eng_init, pdds_eng_prepare_grid, pdds_eng_start, pdds_eng_stop,  
    pdds_eng_set_tone, pdds_eng_poll, pdds_eng_is_ready, pdds_eng_actual_mHz  
};  
  
const VfoEngine* vfo_engine_pdds(void) { return &s_pdds_engine; }
