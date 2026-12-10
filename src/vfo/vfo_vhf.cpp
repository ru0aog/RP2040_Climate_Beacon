/**  
 * ============================================================================  
 *  vfo_vhf.cpp — УКВ-генератор несущей для RP2040 (30..150 МГц, CW)  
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
  
#include "vfo_vhf.h"
#include "../trx/core_sync.h"   // core_sync_core1_poll — парковка из дизер-цикла
  
#include "hardware/pio.h"  
#include "hardware/clocks.h"  
#include "hardware/pll.h"  
#include "hardware/sync.h"  
#include "hardware/timer.h"  
#include "hardware/vreg.h"  
#include "hardware/structs/ssi.h"  
#include "hardware/structs/pll.h"  
#include "pico/multicore.h"  
#include <math.h>  
#include <string.h>  
  
// ДИАГНОСТИКА  
#define BOOST_DEBUG              0   // 0 — выключить отладочную печать блока разгона  
#define vhf_PLL_DEBUG            0   // 0 — выключить отладочную печать подбора кандидатов  
#define PLL_RUNTIME_DEBUG        0   // 0 — выключить отладочную печать блока PLL  
  
// ============================================================================  
// МНОГОКРИТЕРИАЛЬНЫЙ АВТОТЮН PLL (ВЕРСИЯ С REFDIV И CTZ-ФИЛЬТРОМ)  
// ============================================================================  
#define vhf_INT_PENALTY         500000000ULL // запрет pio_int < 1 (int=1 — штатный режим УКВ)    
#define vhf_SPUR_MIN_OFFSET_HZ  1000000ULL   // запретный пояс FRAC8-спура, Гц  
#define vhf_DMIN_CEILING        280000000ULL // гейт близкой гребёнки дизера (~6.5% от 2^32)  
#define vhf_K8_BELT             (1u << 25)   // пояс отсечения у якорей k/8  
#define vhf_SPUR_HORIZON_HZ     3000000ULL   // спур ближе 3 МГц — штраф за уровень  
  
// Структура детальной калькуляции штрафов  
struct VhfMetricBreakdown {  
    uint32_t raw_step;  
    uint32_t frac;  
    uint32_t ctz_val;  
    uint64_t ctz_penalty;  
    uint64_t center_dist;  
    uint64_t mash_penalty;  
    uint64_t clk_penalty;  
    uint64_t int_penalty;  
    uint64_t spur_power_pen;   // аналитическая цена уровня FRAC8-спура (∝ A/D² + prox³)  
    uint64_t total_metric;  
};  
  
// ============================================================================  
// ПРОТОТИПЫ ВНУТРЕННИХ ФУНКЦИЙ ФАЙЛА  
// ============================================================================  
static void detach_peripheral_clock();  
static void __not_in_flash_func(vhf_set_clk_sys)(const VhfPllConfig& cfg, uint32_t vsel);  
void __not_in_flash_func(vfo_vhf_set_clk_sys)(const VhfPllConfig& cfg, uint32_t vsel);  
void __not_in_flash_func(vfo_vhf_dither_reset)(void);  
static VhfToneParams calculate_raw_params_mhz(uint64_t clk_sys_hz, uint64_t mhz_target);  
VhfPllConfig vfo_vhf_find_optimal_pll(unsigned int target_frequency_hz, uint64_t max_clk_limit);  
static uint64_t vhf_pll_metric_verbose(uint64_t clk_sys_hz, uint64_t target_mhz, VhfMetricBreakdown *b, VhfToneParams *out = nullptr);  
// vhf_poll объявлен в vfo_vhf.h — вызывается из loop1() на Core 1      
static float frac_spur_level_db(uint16_t pio_int, uint8_t pio_frac);  
static uint64_t frac_spur_min_off_hz(uint16_t pio_int, uint8_t pio_frac,  
                                     uint64_t clk_sys_hz);  
void vfo_vhf_clk_boost_arm(void);    
void __not_in_flash_func(vfo_vhf_set_tone)(uint8_t tone_index);   // используется в clk_boost_enter до определения  
double vfo_vhf_actual_hz(uint8_t tone_index);                     // используется в init до определения  
static void vhf_rebuild_tone_table(uint64_t base_freq_mhz, uint64_t step_mhz);    
static vreg_voltage vsel_for(uint64_t clk_hz);  
static uint16_t vsel_to_mv(uint32_t vsel);  
  
static uint64_t vhf_base_mhz = 0;   // базовый тон сетки, мГц  
static uint64_t vhf_step_mhz = 0;   // шаг сетки, мГц  
  
// Глобальные профили тактирования  
VhfPllConfig vhf_pll_nominal   = { 133, 6, 2, 1, 133000000ULL, (uint32_t)VREG_VOLTAGE_DEFAULT, false, 1, 256 };      
VhfPllConfig vhf_pll_overclock = { 69,  3, 2, 1, 138004025ULL, (uint32_t)VREG_VOLTAGE_DEFAULT, false, 1, 256 };      
VhfPllConfig vhf_pll_ceiling   = { 95,  3, 1, 1, 380011083ULL, (uint32_t)VREG_VOLTAGE_1_30,    true,  1, 256 };      
  
volatile bool vhf_clk_boosted = false;  
  
// Паспортные лимиты (замена flash-значениям; поднимаются setter'ом).  
// Для УКВ дефолт — аппаратный потолок: 2 м требует clk_sys ~292 МГц,  
// при 133 МГц скан не выйдет за 66.5 МГц несущей.  
uint32_t vhf_max_clk_sys_hz = 420000000u;    
uint32_t vhf_max_pll_vco_hz = 4200000000u;   // VCO до 4.2 ГГц (разгонный потолок)  
  
// Коррекция кварца (замена Flash [XOSC_PPB])  
int32_t vhf_xosc_corr_ppb = (int32_t)vhf_XOSC_DEFAULT_PPB;  
  
void vfo_vhf_set_clock_limits(uint32_t clk_sys_hz, uint32_t pll_vco_hz) {  
    if (clk_sys_hz)  vhf_max_clk_sys_hz = clk_sys_hz;  
    if (pll_vco_hz)  vhf_max_pll_vco_hz = pll_vco_hz;  
}  
void vfo_vhf_set_xosc_corr_ppb(int32_t ppb) { vhf_xosc_corr_ppb = ppb; }    
    
// Калиброванная частота кварца с поправкой ppb    
uint64_t vhf_calibrated_xosc_hz(void) {    
    return (uint64_t)XOSC_HZ +    
           (uint64_t)((int64_t)XOSC_HZ * vhf_xosc_corr_ppb / 1000000000LL);    
}    
    
// Эффективные лимиты: минимум из паспортных и аппаратного барьера    
uint64_t vhf_effective_clk_max(void) {    
    uint64_t lim = vhf_max_clk_sys_hz;    
    return (lim < vhf_CLK_SYS_MAX_HZ) ? lim : vhf_CLK_SYS_MAX_HZ;    
}    
uint64_t vhf_effective_pll_max(void) {    
    uint64_t lim = vhf_max_pll_vco_hz;    
    return (lim < vhf_PLL_MAX_HZ) ? lim : vhf_PLL_MAX_HZ;    
}    
  
// PIO-программа меандра (цикл из 2 тактов)  
static const uint16_t vhf_square_instructions[] = {  
    0xe001,  
    0xe000  
};  
static const pio_program_t vhf_square_program = {  
    .instructions = vhf_square_instructions,  
    .length = 2,  
    .origin = -1,  
    .pio_version = 0  
};  
  
// Физическое размещение массива в RAM (.time_critical — гарантия ОЗУ)  
VhfToneParams __attribute__((section(".time_critical.vhf_tones"))) vhf_tones[vfo_vhf_MAX_TONES];  
  
// Состояние генератора  
static PIO      vhf_pio = pio0;  
static uint     vhf_sm = 0;  
static uint     vhf_offset = 0;  
static bool     vhf_prog_loaded = false;  
static uint8_t  vhf_pin = 255;  
static uint8_t  vhf_ntones = 0;  
static vfo_vhf_engine_t vhf_engine = vfo_vhf_ENGINE_DITHER;  
static bool     vhf_running = false;  
  
static uint8_t current_active_tone = vhf_TONE_NONE;  
static volatile bool tone_changed = false;  
static volatile bool dither_reset_pending = false;  // флаг сброса накопителей MASH-дизера  
  
// Межъядерный аппаратный спинлок  
static spin_lock_t* vhf_spin_lock = nullptr;  
  
// Переменные обмена данными между ядрами (защищены спинлоком)  
static volatile uint32_t dds_step = 0;  
static volatile uint32_t target_pio_int = 8;  
static volatile uint32_t target_pio_frac8 = 0;  
// Глубина FRAC-дизера как битовая маска ГПСЧ, выбирается по pio_int  
// при смене тона: 0x03 → ±3, 0x01 → ±1, 0x00 → выключен.  
static volatile uint32_t vhf_frac_dither_mask = 0x03u;  
volatile uint8_t vhf_narrowband_mode = 0;   // 0 = обычный дизер, 1 = узкая полоса  
  
// Состояние встроенного ГПСЧ Xorshift32  
#define vhf_RAND_SEED_INIT 0xACE1u  
static volatile uint32_t xorshift_state = vhf_RAND_SEED_INIT;  
  
static uint32_t current_clk_sys_hz = 120000000;  
  
static double   cached_step_hz = 100.0;  
static uint32_t cached_base_freq_hz = 3500000;  
  
/**  
 * @brief Отсоединение периферийного домена clk_peri от системной шины.  
 *  
 * Переводит clk_peri на безопасный источник (PLL_USB 48 МГц), изолируя  
 * периферию от домена clk_sys на время перепрограммирования pll_sys.  
 */  
static void __not_in_flash_func(detach_peripheral_clock)() {  
    clock_configure(clk_peri, 0, CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB, 48 * 1000000, 48 * 1000000);  
}  

// Прямая инициализация pll_sys регистрами — pll_init() из SDK  
// ассертит VCO > 1600 МГц (invalid_params_if), а наш скан  
// допускает VCO до 4.2 ГГц. Последовательность = pll_init SDK.  
static void __not_in_flash_func(vhf_pll_init_hw)(uint32_t refdiv, uint32_t fbdiv,  
                                               uint32_t p1, uint32_t p2) {  
    // refdiv  
    hw_write_masked(&pll_sys_hw->cs,  
                    refdiv << PLL_CS_REFDIV_LSB,  
                    PLL_CS_REFDIV_BITS);  
    // выключить PLL и VCO  
    pll_sys_hw->pwr = 0xFFFFFFFFu;  
    // множитель  
    pll_sys_hw->fbdiv_int = fbdiv;  
    // включить PLL + VCO (postdiv пока выключен)    
    hw_clear_bits(&pll_sys_hw->pwr, PLL_PWR_PD_BITS | PLL_PWR_VCOPD_BITS);    
    // ждать LOCK с таймаутом: на разгонном VCO (>1.6 ГГц) захват    
    // может не состояться — вечный цикл = WD-рестарт    
    uint32_t t = 200000;   // ~мс порядка    
    while (!(pll_sys_hw->cs & PLL_CS_LOCK_BITS) && --t) tight_loop_contents();    
    // постделители и включить выход  
    pll_sys_hw->prim = (p1 << PLL_PRIM_POSTDIV1_LSB) | (p2 << PLL_PRIM_POSTDIV2_LSB);  
    hw_clear_bits(&pll_sys_hw->pwr, PLL_PWR_POSTDIVPD_BITS);  
}  

/**  
 * @brief Безопасное динамическое перепрограммирование pll_sys и напряжения vreg.  
 *  
 * Двухранговый сдвиг частоты и питания, пересчёт делителя XIP_SSI (BAUDR),  
 * аппаратный мониторинг LOCK, самопроверка частоты с 3 ретраями и  
 * фолбэк на номинал.  
 */  
static void __not_in_flash_func(vhf_set_clk_sys)(const VhfPllConfig& cfg_in, uint32_t vsel) {  
    VhfPllConfig cfg = cfg_in;  
    if (cfg.refdiv == 0) cfg.refdiv = 1;   // защита от неинициализированного поля  
  
    // p1=1 недокументированно делит пополам на VCO < ~2.8 ГГц — отклоняем  
    if (cfg.p1 < 2) {  
        cfg = vhf_pll_nominal;  
    }  
  
    uint32_t target_clk_hz = (uint32_t)(((uint64_t)cfg.fbdiv * vhf_calibrated_xosc_hz()) / (uint64_t)(cfg.refdiv * cfg.p1 * cfg.p2));    
    // Реальная частота шины — после делителя: именно она тактирует    
    // ядро и SSI, и её надо сравнивать/закладывать в baudr.    
    uint32_t div_q8_pre = (cfg.clk_sys_div_q8 == 0) ? 256u : cfg.clk_sys_div_q8;    
    uint32_t clk_eff_hz = (uint32_t)((uint64_t)target_clk_hz * 256ULL / div_q8_pre);    
    bool is_overclocking = (clk_eff_hz > current_clk_sys_hz);    
  
    if (is_overclocking) {  
        vreg_set_voltage((vreg_voltage)vsel);  
        busy_wait_us(500);  
    }  
  
    detach_peripheral_clock();  
    uint32_t ints_status = save_and_disable_interrupts();  
  
    // clk_sys -> XOSC 12 МГц (SCK флэша 6 МГц, безопасно)  
    clock_configure(clk_sys,  
                    CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
                    CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,  
                    vhf_calibrated_xosc_hz(), vhf_calibrated_xosc_hz());  
    // Прямая запись fbdiv — pll_init() ассертит VCO > 1600 МГц,    
    // а скан допускает до 4.2 ГГц (это и был источник рестарта).    
    vhf_pll_init_hw(cfg.refdiv, cfg.fbdiv, cfg.p1, cfg.p2);    
    bool pll_locked = true;   // LOCK уже дождали внутри    
  
    // === BAUDR: ОГРАНИЧЕНИЕ ТАКТИРОВАНИЯ ФЛЭША СТРОГО <= 48 МГц ===  
    const uint32_t FLASH_SAFE_MAX_HZ = 48000000u;  
    uint32_t ssi_baud = (uint32_t)((clk_eff_hz + FLASH_SAFE_MAX_HZ - 1) / FLASH_SAFE_MAX_HZ);    
  
    ssi_baud = (ssi_baud + 1u) & ~1u;   // округление вверх до чётного (требование SSI)  
    if (ssi_baud < 2u)  ssi_baud = 2u;  
    if (ssi_baud > 34u) ssi_baud = 34u;  
  
    ssi_hw->ssienr = 0;                 // выключить SSI — иначе baudr не запишется  
    ssi_hw->baudr  = ssi_baud;  
    ssi_hw->ssienr = 1;                 // включить обратно  
  
    // Дробный делитель CLK_SYS (24.8): 256 = 1.0 (выкл).  
    // Пишем ДО переключения на PLL_SYS: иначе на один такт clk_sys  
    // получает pll_out без делителя (1164 МГц) — глитч -> зависание.  
    // Делитель действует на auxsrc-выход, на XOSC-фазу не влияет  
    // (XOSC 12 МГц / D ~ 4 = 3 МГц — тоже безопасно).  
    uint32_t div_q8 = (cfg.clk_sys_div_q8 == 0) ? 256u : cfg.clk_sys_div_q8;  
    clocks_hw->clk[clk_sys].div = div_q8;  
  
    // clk_sys -> PLL_SYS. ВАЖНО: freq = clk_eff_hz, а не pll_out —  
    // SDK внутри пишет div = src_freq/freq ≈ D (целая часть).  
    // Если передать pll_out — SDK запишет div=1.0 ПОСЛЕ переключения  
    // на PLL_SYS: один такт на ~1.1 ГГц -> зависание -> WD-рестарт.  
    clock_configure(clk_sys,    
                    CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,    
                    CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,    
                    target_clk_hz, clk_eff_hz);    
    
    // Доводим дробную часть делителя до точного 24.8    
    clocks_hw->clk[clk_sys].div = div_q8;    
  
    restore_interrupts(ints_status);  
  
    // --- Самопроверка: при промахе повторяем ВЕСЬ цикл переключения ---  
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
        // полный ре-секвенс: назад на XOSC, переинициализация PLL, вперёд  
        uint32_t ints2 = save_and_disable_interrupts();  
        clock_configure(clk_sys,  
                        CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
                        CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,  
                        vhf_calibrated_xosc_hz(), vhf_calibrated_xosc_hz());  
        vhf_pll_init_hw(cfg.refdiv, cfg.fbdiv, cfg.p1, cfg.p2);    
        clocks_hw->clk[clk_sys].div = div_q8;   // до переключения — анти-глитч  
        clock_configure(clk_sys,    
                        CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,    
                        CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,    
                        target_clk_hz, clk_eff_hz);   // SDK div ≈ D, не 1.0    
        clocks_hw->clk[clk_sys].div = div_q8;         // точная дробная часть    
        restore_interrupts(ints2);  
    }    
    uint32_t meas_khz_final = meas_khz;  
  
    if (!locked_ok) {  
        // 3 промаха подряд — безопасный откат на номинал,  
        // чтобы таблица тонов не считалась от несуществующей частоты  
        clock_configure(clk_sys,  
                        CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
                        CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,  
                        vhf_calibrated_xosc_hz(), vhf_calibrated_xosc_hz());  
  
        vhf_pll_init_hw(vhf_pll_nominal.refdiv, vhf_pll_nominal.fbdiv,    
                        vhf_pll_nominal.p1, vhf_pll_nominal.p2);    
        clocks_hw->clk[clk_sys].div = 256u;   // делитель 1.0 ДО переключения    
        clock_configure(clk_sys,    
                        CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,    
                        CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,    
                        vhf_pll_nominal.clk_sys_hz, vhf_pll_nominal.clk_sys_hz);    
        clocks_hw->clk[clk_sys].div = 256u;   // страховка, если configure тронул div    
        current_clk_sys_hz = vhf_pll_nominal.clk_sys_hz;    
        return;    
    }  
  
    current_clk_sys_hz = meas_khz * 1000u;   // реальность, а не желаемое cfg.clk_sys_hz    
    
    if (!is_overclocking) {    
        busy_wait_us(100);    
        vreg_set_voltage((vreg_voltage)vsel);    
    }    
}  

/** Публичная обёртка vhf_set_clk_sys для OCTEST (board_init.cpp). */  
void __not_in_flash_func(vfo_vhf_set_clk_sys)(const VhfPllConfig& cfg, uint32_t vsel) {  
    vhf_set_clk_sys(cfg, vsel);  
}  


// Помощник автоматического определения напряжения ядра под частоту шины  
static vreg_voltage vsel_for(uint64_t clk_hz) {  
    if (clk_hz >= 350000000ULL)      return VREG_VOLTAGE_1_30;  
    else if (clk_hz >= 250000000ULL) return VREG_VOLTAGE_1_25;  
    else if (clk_hz >= 200000000ULL) return VREG_VOLTAGE_1_20;
    else if (clk_hz > 150000000ULL)  return VREG_VOLTAGE_1_15;  
    return VREG_VOLTAGE_DEFAULT;  
}
  
static uint16_t vsel_to_mv(uint32_t vsel) {  
    // vreg_voltage: VREG_VOLTAGE_0_80 == 5, шаг 50 мВ, максимум 1_30 == 1300 мВ  
    return (uint16_t)(900 + (vsel - VREG_VOLTAGE_0_90) * 50);  
}  
  
/** @brief Взвести флаг BOOST до следующего vfo_vhf_init()/boost_enter().  
 *  Атомарно для RP2040 (single-core write). */  
void vfo_vhf_clk_boost_arm(void) {  
    vhf_clk_boosted = true;  
}  
  
void vfo_vhf_clk_boost_enter(unsigned int target_freq_hz) {  
    if (target_freq_hz == 0) {  
        vhf_clk_boosted = true;  
        return;  
    }  
  
    // 1. Поиск оптимума (один проход)  
    VhfPllConfig opt = vfo_vhf_find_optimal_pll(target_freq_hz, vhf_effective_clk_max());  
  
    // 2. Сравнение метрик  
    uint64_t target_mhz = (uint64_t)target_freq_hz * 1000ULL;  
    VhfToneParams dummy;  
    VhfMetricBreakdown brk_opt;  
    uint64_t metric_opt = vhf_pll_metric_verbose(opt.clk_sys_hz, target_mhz, &brk_opt, &dummy);  
    VhfMetricBreakdown brk_cur;  
    uint64_t metric_cur = vhf_pll_metric_verbose(current_clk_sys_hz, target_mhz, &brk_cur, &dummy);
  
    if (metric_opt >= metric_cur || opt.clk_sys_hz == current_clk_sys_hz) {  
        cached_base_freq_hz = target_freq_hz;  
        vhf_base_mhz = (uint64_t)target_freq_hz * 1000ULL;   // мГц  
  
        // Перестраиваем таблицу под новые параметры  
        vhf_rebuild_tone_table(vhf_base_mhz, vhf_step_mhz);  
  
        // Записываем новые параметры в защищённые спинлоком переменные.  
        // vfo_vhf_set_tone(0) внутри взведёт tone_changed = true!  
        vfo_vhf_set_tone(0);  
  
        // Микропауза: Core 1 гарантированно увидит флаг и применит шаг    
        // БЕЗ перезапуска ядра.    
        busy_wait_us(10);    
    // дизер-конвейер снят — vhf_running не взводим    
        return;    
    }    
  
    // 3. Стоп-флаг дизера + пин в Z — PLL-переключение рвёт тактирование,    
    // SM на последнем clkdiv выдал бы меандр на съезжающей частоте.    
    vhf_running = false;      
    busy_wait_us(100);    
    if (vhf_prog_loaded)    
        pio_sm_set_consecutive_pindirs(vhf_pio, vhf_sm, vhf_pin, 1, false);    
    cached_base_freq_hz = target_freq_hz;         
    vhf_base_mhz = (uint64_t)target_freq_hz * 1000ULL;   // как в soft-ветке  
    
    // 4. Напряжение: профиль поиска с подстраховкой таблицей    
    uint32_t vsel = opt.vsel;  
    if (vsel == 0 || vsel < (uint32_t)VREG_VOLTAGE_1_10) {  
        vsel = (uint32_t)vsel_for(opt.clk_sys_hz);  
    }  
  
    // 5. Сдвиг частоты и питания (внутри: детач clk_peri, сброс PLL)  
    vhf_set_clk_sys(opt, vsel);  
  
    // 6. Пересчёт таблиц под новую clk_sys  
    vhf_rebuild_tone_table(vhf_base_mhz, vhf_step_mhz);  
    vfo_vhf_set_tone(0);  
    tone_changed = true;          // страховка для Core 1  
  
    vhf_pll_overclock = opt;       // активный профиль сеанса  
  
    if (vhf_engine == vfo_vhf_ENGINE_DITHER) {    
        tone_changed = true;    
        vhf_running = true;    
    }    
  
    uint32_t vco_print_mhz = (uint32_t)(((uint64_t)opt.fbdiv * vhf_calibrated_xosc_hz()) / (1000000ULL * opt.refdiv));  
  
#if BOOST_DEBUG  
    Serial.printf("[BOOST  ] ON   clk_sys=%7.3f MHz  refdiv=%lu  fbdiv=%3lu  p1=%lu  p2=%lu  VCO=%4lu MHz  VSEL=%4u mV  FLASH=%6.3f MHz (BAUDR=%u)\n",  
                opt.clk_sys_hz / 1000000.0,  
                (unsigned long)opt.refdiv,  
                (unsigned long)opt.fbdiv,  
                (unsigned long)opt.p1,  
                (unsigned long)opt.p2,  
                (unsigned long)vco_print_mhz,  
                (unsigned)vsel_to_mv(vsel),  
                opt.clk_sys_hz / 1000000.0 / (double)ssi_hw->baudr,  
                (unsigned)ssi_hw->baudr);  
#endif  
    vhf_clk_boosted = true;  
}  
  
/**  
 * @brief Выход из boost: возврат на vhf_pll_nominal и штатное напряжение.  
 * Понижение VREG выполняется ПОСЛЕ снижения частоты (логика в vhf_set_clk_sys).  
 */  
void vfo_vhf_clk_boost_exit(void) {    
    if (!vhf_clk_boosted) return;    
    
    // Глушим дизер и выход на время переключения PLL —    
    // vhf_poll не должен писать clkdiv на провалившейся clk_sys.    
    vhf_running = false;    
    busy_wait_us(100);    
    if (vhf_prog_loaded)    
        pio_sm_set_consecutive_pindirs(vhf_pio, vhf_sm, vhf_pin, 1, false);    
    
    vhf_set_clk_sys(vhf_pll_nominal, VREG_VOLTAGE_DEFAULT);    
    
    // Пересчёт таблицы под номинальную clk_sys (внутри: current_active_tone=NONE)    
    vhf_rebuild_tone_table((uint64_t)cached_base_freq_hz * 1000ULL,    
                          (uint64_t)(cached_step_hz * 1000.0));    
    vfo_vhf_set_tone(0);    
    tone_changed = true;    
    if (vhf_engine == vfo_vhf_ENGINE_DITHER) vhf_running = true;    
  
    uint64_t vco_mhz = (vhf_calibrated_xosc_hz() * (uint64_t)vhf_pll_nominal.fbdiv)  
                       / ((uint64_t)vhf_pll_nominal.refdiv * 1000000ULL);  
  
#if BOOST_DEBUG  
    Serial.printf("[BOOST  ] OFF  clk_sys=%7.3f MHz  refdiv=%lu  fbdiv=%3lu  p1=%lu  p2=%lu  VCO=%4llu MHz  VSEL=%4u mV  FLASH=%6.3f MHz (BAUDR=%u)\n",  
                  vhf_pll_nominal.clk_sys_hz / 1000000.0,  
                  (unsigned long)vhf_pll_nominal.refdiv,  
                  (unsigned long)vhf_pll_nominal.fbdiv,  
                  (unsigned long)vhf_pll_nominal.p1,  
                  (unsigned long)vhf_pll_nominal.p2,  
                  (unsigned long long)vco_mhz,  
                  (unsigned)vsel_to_mv((uint32_t)VREG_VOLTAGE_DEFAULT),  
                  vhf_pll_nominal.clk_sys_hz / 1000000.0 / (double)ssi_hw->baudr,  
                  (unsigned)ssi_hw->baudr);  
#endif  
    vhf_clk_boosted = false;  
}  
  
/**  
 * @brief Одношаговый ГПСЧ Xorshift32 с глобальным состоянием в ОЗУ.  
 */  
static inline __attribute__((always_inline)) uint32_t __not_in_flash_func(vhf_xorshift32)() {  
    uint32_t x = xorshift_state;  
    x ^= x << 13;  
    x ^= x >> 17;  
    x ^= x << 5;  
    xorshift_state = x;  
    return x;  
}  
  
/**    
 * @brief Одна итерация дизер-конвейера — вызывается из loop1() на Core 1    
 *        рядом с core_sync_core1_poll() (паттерн soft_tx_poll radiomodem).    
 *        Состояние — static: накопители MASH и ГПСЧ живут между вызовами.    
 *        Парковку обслуживает loop1(), здесь её нет.    
 */    
void __not_in_flash_func(vhf_poll)(void) {    
    if (!vhf_running) {  
        sleep_ms(1);   // IDLE: ядро 1 спит, не гоняет шину — помехи 10–30 МГц  
        return;  
    } 
   
    // Резидентные копии параметров тона и состояние накопителей    
    static int32_t  l_step  = 0;    
    static int32_t  l_int   = 8;    
    static int32_t  l_frac  = 0;    
    static uint32_t l_dmask = 0;    
    static uint32_t loc_acc1 = 0;    
    static uint32_t loc_acc2 = 0;    
    static uint32_t loc_m2_carry_prev = 0;    
    static uint32_t loc_rand_state = vhf_RAND_SEED_INIT;    
    static volatile uint32_t *clkdiv_reg = nullptr;    
    static uint32_t poll_cnt = 0;    
    
    if (clkdiv_reg == nullptr) {    
        clkdiv_reg = &vhf_pio->sm[vhf_sm].clkdiv;    
        loc_rand_state = xorshift_state;    
    }    
    
    // Разряженный опрос флага обмена данными    
    if ((poll_cnt & ((1u << 6) - 1u)) == 0u) {    
        if (__builtin_expect(tone_changed, 0)) {    
            uint32_t save = spin_lock_blocking(vhf_spin_lock);    
            l_step  = (int32_t)dds_step;    
            l_int   = (int32_t)target_pio_int;    
            l_frac  = (int32_t)target_pio_frac8;    
            l_dmask = vhf_frac_dither_mask;    
            if (dither_reset_pending) {    
                loc_acc1 = 0;    
                loc_acc2 = 0;    
                loc_m2_carry_prev = 0;    
                loc_rand_state = xorshift_state;    
                dither_reset_pending = false;    
            }    
            tone_changed = false;    
            spin_unlock(vhf_spin_lock, save);    
        }    
    }    
    poll_cnt++;    
    
    // === 1. ГПСЧ XORSHIFT32 ===    
    loc_rand_state ^= loc_rand_state << 13;    
    loc_rand_state ^= loc_rand_state >> 17;    
    loc_rand_state ^= loc_rand_state << 5;    
    
    // === 2. ДИЗЕРИНГ ЦЕЛОЙ ЧАСТИ ШАГА (4 бита RPDF) ===    
    int32_t r_bits = (int32_t)(loc_rand_state & 0x0Fu);    
    int32_t step = l_step + ((r_bits << 1) - 15);    
    
    int32_t total_correction = 0;    
    
    // === 3. АВТОНОМНОЕ ПЕРЕКЛЮЧЕНИЕ ПОРЯДКА MASH ===    
    if (l_dmask == 0u) {    
        uint32_t old_acc = loc_acc1;    
        loc_acc1 += (uint32_t)step;    
        total_correction = (loc_acc1 < old_acc);    
    } else {    
        uint32_t carry1 = __builtin_add_overflow(loc_acc1, (uint32_t)step, &loc_acc1) ? 1u : 0u;    
        uint32_t carry2 = __builtin_add_overflow(loc_acc2, loc_acc1, &loc_acc2) ? 1u : 0u;    
        total_correction = (int32_t)carry1 + (int32_t)carry2 - (int32_t)loc_m2_carry_prev;    
        loc_m2_carry_prev = carry2;    
    }    
    
    // === 4. СБОРКА ТЕКУЩЕЙ ФРАКЦИИ ===    
    int32_t current_frac = l_frac + total_correction;    
    int32_t current_int  = l_int;    
    
    // === 5. TPDF FRAC-ДИЗЕР ===    
    if (l_dmask != 0u) {    
        uint32_t r1 = (loc_rand_state >> 8)  & l_dmask;    
        uint32_t r2 = (loc_rand_state >> 16) & l_dmask;    
        current_frac += (int32_t)(r1 + r2) - (int32_t)l_dmask;    
    }    
    
    current_int  += (current_frac >> 8);    
    current_frac &= 0xFF;    
    
    *clkdiv_reg = ((uint32_t)current_int << 16) | ((uint32_t)current_frac << 8);    
}    
  
// Минимальное КОЛЬЦЕВОЕ расстояние dds_step до якорей k/8 (единицы 2^-32).  
// Якоря: k * 2^29, k = 0..7. Максимум результата = 2^28.  
static uint32_t dds_step_min_dist_to_k8(uint32_t step) {  
    uint32_t best = (1u << 28);          // теоретический максимум  
    for (uint32_t k = 0; k < 8; k++) {  
        uint32_t a = k << 29;            // якорь k/8 шкалы  
        uint32_t d = step - a;           // беззнаковая разность — уже на кольце  
        if (d > 0x80000000u) d = 0u - d; // min(d, 2^32 - d)  
        if (d < best) best = d;  
    }  
    return best;  
}  
  
// Штраф за мощность спура: pen = 2^30 · (A/16384) · (64/D)²  
static uint64_t frac_spur_power_pen(uint16_t pio_int, uint8_t pio_frac) {  
    if (pio_frac == 0) return 0;  
    uint64_t D_x256 = (uint64_t)pio_int * 256ULL + pio_frac;  
    uint64_t A      = (uint64_t)pio_frac * (256u - pio_frac);       // ≤16384  
    uint64_t pen = ((uint64_t)A << 46) / (D_x256 * D_x256);  
    return pen;  
}  
  
static uint64_t vhf_pll_metric_verbose(uint64_t clk_sys_hz, uint64_t target_mhz,  
                                      VhfMetricBreakdown *b, VhfToneParams *out) {  
    VhfToneParams test = calculate_raw_params_mhz(clk_sys_hz, target_mhz);  
    if (out) *out = test;  
  
    memset(b, 0, sizeof(VhfMetricBreakdown));  
    b->frac = test.pio_frac;  
    b->raw_step = test.dds_step;  
  
    // 1. Идеальный узел: ни дробной части, ни остатка DDS  
    if (test.pio_frac == 0 && test.dds_step == 0) {  
        return 0;  
    }  
  
    // 1a. Уровень FRAC8-спура: штраф ~ A/D²  
    // Отстройку спура считаем ОДИН раз и переиспользуем в level-пенальти ниже.  
    uint64_t spur_off = frac_spur_min_off_hz(test.pio_int, test.pio_frac, clk_sys_hz);  
  
    b->spur_power_pen = frac_spur_power_pen(test.pio_int, test.pio_frac);  
    if (spur_off != UINT64_MAX && spur_off < vhf_SPUR_HORIZON_HZ) {  
        uint64_t prox   = vhf_SPUR_HORIZON_HZ - spur_off;  
        uint64_t prox_q = prox / 1024ULL;  
        b->spur_power_pen += (prox_q * prox_q * prox_q) << 4;  
    }  
    b->total_metric += b->spur_power_pen;           // позиция спура учтена  
  
    // 2. frac=0 без дизера — ЧИСТЫЙ узел, штрафа нет.    
    // (dds_step — неприменяемый остаток квантования, на спектр не влияет)    
  
    // 2b. Простые дроби FRAC8 → короткий период паттерна → когерентный спур  
    {  
        uint32_t f = test.pio_frac;  
        uint32_t ctz = (f == 0) ? 8 : (uint32_t)__builtin_ctz(f);  
        b->ctz_val = ctz;  
        if (ctz >= 5) {                                   // знаменатель ≤ 8  
            b->ctz_penalty = (1ULL << (ctz + 26)) + (1ULL << 33);  
        }  
        b->total_metric += b->ctz_penalty;  
    }  
  
    // 3. Подошва: clk·int к эталону 400M·55 — только для дизерного режима.    
    // При pio_int=1 плотность коррекции бессмысленна (дизер off).    
    if (test.pio_int >= 2) {    
        const uint64_t DEN_REF = 400000000ULL * 55ULL;    
        uint64_t dens = clk_sys_hz * (uint64_t)test.pio_int;    
        if (dens < DEN_REF) {    
            b->clk_penalty = ((DEN_REF - dens) * (1ULL << 30)) / DEN_REF;    
        } else {    
            b->clk_penalty = 0;    
        }    
        b->total_metric += b->clk_penalty;    
    }    
  
    // 3b. MASH-штрафы сняты вместе с дизером: dds_step не применяется.    
  
    // 4. Запрет только pio_int == 0 (неделим). int=1 — штатный режим УКВ.  
    if (test.pio_int < 1) {    
        b->int_penalty = vhf_INT_PENALTY;
        b->total_metric += b->int_penalty;  
    }  
  
    // Level-пенальти: спуры хуже -30 dBc дорожают квадратично,  
    // с коэффициентом дальности kdist: у несущей штраф полный,  
    // за горизонтом ФНЧ — остаточный.  
    if (test.pio_frac != 0 && test.pio_int != 0) {  
        float lvl_db = frac_spur_level_db(test.pio_int, test.pio_frac);  
        if (lvl_db > -30.0f) {  
            float over = lvl_db + 30.0f;  
            uint64_t base = (uint64_t)(over * over) << 22;  
  
            float kdist;  
            if      (spur_off == UINT64_MAX)          kdist = 1.0f;  
            else if (spur_off >= vhf_SPUR_HORIZON_HZ)  kdist = 0.1f;  
            else kdist = 1.0f - 0.9f * ((float)spur_off / (float)vhf_SPUR_HORIZON_HZ);  
  
            uint64_t pen = (uint64_t)((double)base * kdist);  
            b->spur_power_pen += pen;  
            b->total_metric   += pen;  
        }  
    }  
  
    // 5. Ошибка частоты — главный критерий для CW-несущей.  
    // f_act = clk/(2·(int+frac/256)); вес <<20: 1 кГц ошибки ≈ 1e9,  
    // перекрывает спур-штрафы (~1e11) начиная со ~100 кГц.  
    {  
        double div = (double)test.pio_int + (double)test.pio_frac / 256.0;  
        if (div > 0.0) {  
            double f_act = (double)clk_sys_hz / (2.0 * div);  
            double err = f_act - (double)target_mhz / 1000.0;  
            if (err < 0) err = -err;  
            b->total_metric += (uint64_t)(err * 1048576.0);   // err_hz << 20  
        }  
    }  
  
    return b->total_metric;    
}    
    
// Метрика кандидата    
static uint64_t vhf_pll_metric(uint64_t clk_sys_hz, uint64_t target_mhz, VhfToneParams *out) {  
    VhfMetricBreakdown b;  
    return vhf_pll_metric_verbose(clk_sys_hz, target_mhz, &b, out);  
}  
  
/**  
 * @brief Прецизионный расчёт параметров PIO-делителя для целевой частоты  
 *        в миллигерцах (0.001 Гц). Целочисленная арифметика.  
 */  
static VhfToneParams calculate_raw_params_mhz(uint64_t clk_sys_hz, uint64_t mhz_target) {  
    // Границы УКВ-диапазона в миллигерцах (30 .. 150 МГц)  
    if (mhz_target < 30000000000ULL)  mhz_target = 30000000000ULL;  
    if (mhz_target > 150000000000ULL) mhz_target = 150000000000ULL;  
  
    uint64_t clocks_per_period = 2ULL;  
    uint64_t vfo_denom = mhz_target * clocks_per_period;  
  
    // Делитель PIO в формате 16.8: int + frac8/256  
    uint64_t pio_div_fixed8 = ((clk_sys_hz * 256ULL) * 1000ULL) / vfo_denom;  
    uint8_t  frac8 = (uint8_t)(pio_div_fixed8 & 0xFFu);  
  
    VhfToneParams params;  
  
    params.pio_int  = pio_div_fixed8 >> 8;  
    params.pio_frac = frac8;  
  
    params.target_freq_chz = (uint32_t)(mhz_target / 10ULL);  
  
    if (params.pio_int < 1) {   // УКВ: int=1 штатный режим (f = clk/2)  
        params.pio_int  = 1;  
        params.pio_frac = 0;  
    }  
  
    // Суб-LSB остаток: ошибка квантования ниже одного frac8-LSB делителя.  
    uint64_t clk_sys_rem   = ((clk_sys_hz * 256ULL) * 1000ULL) % vfo_denom;  
    uint64_t intermediate  = (clk_sys_rem << 16) / vfo_denom;  
    uint64_t remainder_low = (clk_sys_rem << 16) % vfo_denom;  
  
    params.dds_step = (uint32_t)((intermediate << 16)  
                               + ((remainder_low << 16) / vfo_denom));  
  
    // Принудительная нечётность шага: gcd(dds_step, 2^32) = 1,  
    // период паттерна = 2^32 отсчётов → гребёнка в шумовую полку.  
    if (params.dds_step != 0) params.dds_step |= 1u;  
  
    return params;  
}  
  
// Хелпер: ближайшая к несущей FRAC8-спуровая линия среди первых 4 гармоник  
// периода переполнения дробного байта для делителя D = int + frac/256.  
static uint64_t frac_spur_min_off_hz(uint16_t pio_int, uint8_t pio_frac, uint64_t clk_sys_hz) {  
    if (pio_frac == 0) return UINT64_MAX;               // деление целочисленное — спуров нет  
    uint64_t div_x256 = (uint64_t)pio_int * 256ULL + pio_frac;  
    if (div_x256 == 0) return UINT64_MAX;  
    uint64_t best = UINT64_MAX;  
    for (uint32_t k = 1; k <= 4; k++) {  
        uint32_t m  = ((uint32_t)pio_frac * k) & 0xFFu;  
        uint32_t fd = (m < 256u - m) ? m : 256u - m;    // 0..128  
        if (fd == 0) continue;                          // гармоника на тоне — пропускаем  
        uint64_t off = clk_sys_hz * fd / div_x256;      // отстройка гармоники, Гц  
        if (off < best) best = off;  
    }  
    return best;  
}  
  
// Оценка уровня главной пары FRAC8-спуров, dBc.  
// Модель: пилообразная ФМ с глубиной Δφ = f·(256−f)/(256·D) такта VCO;  
// L1 ≈ 10·log10( f·(256−f) / (32·π²·D²) ) — потолок, без sinc-огибающей.  
static float frac_spur_level_db(uint16_t pio_int, uint8_t pio_frac) {  
    if (pio_frac == 0 || pio_int == 0) return -999.0f;  
    float D = (float)pio_int + (float)pio_frac / 256.0f;  
    float f = (float)pio_frac;  
    float p2 = f * (256.0f - f);  
    float lvl = 10.0f * log10f(p2 / (32.0f * 9.8696f * D * D));  
    return lvl - 21.0f;   // поправка, откалиброванная на 3-х измеренных точках  
}  
  
// ============================================================================  
// МАТРИЧНЫЙ СКАН PLL: refdiv × fbdiv × (p1,p2) с полным арбитражем  
// ============================================================================  
VhfPllConfig vfo_vhf_find_optimal_pll(unsigned int target_frequency_hz, uint64_t max_clk_limit) {  
  
    uint64_t crystal_hz = vhf_calibrated_xosc_hz();  
    uint64_t target_mhz = (uint64_t)target_frequency_hz * 1000ULL; // миллигерцы  
  
    uint64_t clk_limit = (max_clk_limit == 0) ? vhf_effective_clk_max() : max_clk_limit;  
  
    // Дефолтная безопасная конфигурация на случай сбоя  
    VhfPllConfig best_pll = { 133, 6, 2, 1, 133000000ULL, (uint32_t)VREG_VOLTAGE_DEFAULT, false, 1, 256 };  
  
    // Границы УКВ-диапазона (30 .. 150 МГц) в миллигерцах  
    if (target_mhz < 30000000000ULL)  target_mhz = 30000000000ULL;  
    if (target_mhz > 150000000000ULL) target_mhz = 150000000000ULL;  
  
    const uint64_t min_allowed_clk = vhf_CLK_SYS_MIN_HZ;  
    const uint64_t max_allowed_clk = clk_limit;  



#if vhf_PLL_DEBUG  
    Serial.printf("[PLLDBG] limits: clk_sys<=%lu MHz, VCO<=%lu MHz\n",    
              (unsigned long)(vhf_effective_clk_max() / 1000000ULL),    
              (unsigned long)(vhf_effective_pll_max() / 1000000ULL));    
    Serial.printf("[PLLDBG] scan range: %lu .. %lu MHz (target=%u)\n",    
              (unsigned long)(min_allowed_clk / 1000000ULL),    
              (unsigned long)(max_allowed_clk / 1000000ULL),    
              target_frequency_hz);    
#endif  
  
    // ---- Классификаторы и состояние арбитража ----  
    uint64_t min_dds_metric    = UINT64_MAX;  
    bool     best_forbidden    = true;  
    uint32_t n_arbit           = 0;  
  
    // --- отдельный трекер лучшего frac=0-кандидата ---  
    uint64_t best_frac0_metric   = UINT64_MAX;  
    uint64_t best_frac0_clk      = 0;  
    uint32_t best_frac0_fbdiv    = 0, best_frac0_p1 = 0, best_frac0_p2 = 0;  
    uint32_t best_frac0_refdiv   = 0;  
    uint32_t n_frac0_seen        = 0;  
  
#if vhf_PLL_DEBUG  
    struct CandLog {  
        uint64_t clk, vco, metric, spur_off;  
        uint32_t fbdiv, p1, p2, refdiv, step;  
        uint16_t pio_int;  
        uint8_t  pio_frac;  
        bool     forbidden, clean;  
        float    spur_lvl;  
    };  
    CandLog top10[20];  
    for (int i = 0; i < 20; i++) top10[i].metric = UINT64_MAX, top10[i].clk = 0;  
#endif  
  
    // ---- Матричный скан: refdiv × fbdiv × (p1,p2) ----  
    for (uint32_t refdiv = 1; refdiv <= 3; refdiv++) {  
        uint64_t ref_hz = crystal_hz / refdiv;   // REFDIV: 1,2,3 → 12,6,4 МГц  
  
        for (uint32_t p1 = 2; p1 <= 7; p1++) {   // p1 >= 2: режим p1=1 делит ровно на 2 при VCO < ~2.8 ГГц  
            for (uint32_t p2 = 1; p2 <= 7; p2++) {  
                if (p1 < p2) continue;   // ВЧ-правило: старший постделитель первым  
                uint32_t pdiv_total = p1 * p2;  
                for (uint32_t fbdiv = 16; fbdiv <= 320; fbdiv++) {  
                    uint64_t vco_hz = ref_hz * fbdiv;  
  
                    if (vco_hz < 750000000ULL) continue;                    // нижний предел VCO (даташит)  
                    if (vco_hz > vhf_effective_pll_max()) continue;          // верхний предел VCO (паспорт)  
  
                    uint64_t clk_sys_hz = vco_hz / (uint64_t)pdiv_total;  
                    if (clk_sys_hz < min_allowed_clk ||  
                        clk_sys_hz > clk_limit) continue;  
  
                    // Единая метрика кандидата  
                    VhfToneParams test;  
                    VhfMetricBreakdown brk;  
                    uint64_t current_dds_metric =  
                        vhf_pll_metric_verbose(clk_sys_hz, target_mhz, &brk, &test);  
  
                    if (test.pio_int < 1) continue;   // УКВ: int=1 разрешён  
  
                    // Гейт плотности коррекции clk·int — только для дизерного    
                    // режима (int >= 2). При pio_int=1 (f = clk/2, 2 м) дизер    
                    // не применяется, плотность коррекции не нужна — гейт    
                    // отсекал бы ВСЕ кандидаты D=1 (292e6 < gate ~544e6).    
                    if (test.pio_int >= 2) {    
                        uint64_t f_out_hz = target_mhz / 1000ULL;    
                        uint64_t prod_max = (max_allowed_clk * max_allowed_clk) / (2ULL * f_out_hz);    
                        uint64_t gate     = 4000000000ULL;    
                        uint64_t cap      = (prod_max * 9ULL) / 10ULL;    
                        if (gate > cap) gate = cap;    
                        if (clk_sys_hz * (uint64_t)test.pio_int < gate) continue;    
                    }    
  
                    // === КЛАСС 1: запретный пояс FRAC8 (многогармонический, k=1..4) ===  
                    uint64_t spur_off_hz = frac_spur_min_off_hz(test.pio_int,  
                                                                test.pio_frac,  
                                                                clk_sys_hz);  
  
                    bool simple_frac = false;  
                    // Вето простых дробей действует только на ВЧ/СЧ (малые/средние int).  
                    // На НЧ гармоники падают как ~1/D² — вето отключаем.  
                    if (test.pio_frac != 0u && test.pio_int <= vhf_SIMPLE_FRAC_INT_MAX) {  
                        uint32_t danger_zone = (test.pio_int <= 14) ? 16u : 8u;  
  
                        for (uint32_t n = 2; n <= 4 && !simple_frac; n++) {  
                            for (uint32_t k = 1; k < n; k++) {  
                                uint32_t anchor = (k * 256u) / n;  
                                uint32_t d = (test.pio_frac > anchor) ? test.pio_frac - anchor  
                                                                      : anchor - test.pio_frac;  
                                if (d < danger_zone) { simple_frac = true; break; }  
                            }  
                        }  
                    }  
  
                    bool frac_forbidden = (test.pio_frac != 0u) &&  
                                          ((spur_off_hz < vhf_SPUR_MIN_OFFSET_HZ) || simple_frac);  
  
                    // === КЛАСС 2: чистота дизера по СЫРОМУ dmin ===  
                    uint32_t dd  = test.dds_step;  
                    uint32_t dmin_raw = (dd < (uint32_t)(0u - dd)) ? dd
                                                                   : (uint32_t)(0u - dd);  
                    bool candidate_clean = (dmin_raw < vhf_DMIN_CEILING);  
                    bool     cand_frac_zero = (test.pio_frac == 0u);  
                    uint32_t cand_d8 = dds_step_min_dist_to_k8(test.dds_step);  
                    (void)cand_frac_zero; (void)cand_d8;  
                    n_arbit++;  
  
                    if (test.pio_frac == 0) {  
                        n_frac0_seen++;  
                        if (current_dds_metric < best_frac0_metric) {  
                            best_frac0_metric = current_dds_metric;  
                            best_frac0_clk    = clk_sys_hz;  
                            best_frac0_fbdiv  = fbdiv;  
                            best_frac0_p1     = p1;  
                            best_frac0_p2     = p2;  
                            best_frac0_refdiv = refdiv;  
                        }  
                    }  
  
#if vhf_PLL_DEBUG  
                    // TOP-20 без дублей по clk_sys  
                    bool dup = false;  
                    for (int i = 0; i < 20; i++)  
                        if (top10[i].clk == clk_sys_hz) { dup = true; break; }  
                    if (!dup && current_dds_metric < top10[19].metric) {  
                        int pos = 19;  
                        while (pos > 0 && current_dds_metric < top10[pos-1].metric) pos--;  
                        for (int k = 19; k > pos; k--) top10[k] = top10[k-1];  
                        top10[pos].clk = clk_sys_hz;  top10[pos].vco = vco_hz;  
                        top10[pos].metric = current_dds_metric;  
                        top10[pos].fbdiv = fbdiv; top10[pos].p1 = p1;  
                        top10[pos].p2 = p2;         top10[pos].refdiv = refdiv;  
                        top10[pos].step = test.dds_step;  
                        top10[pos].pio_int = test.pio_int;  
                        top10[pos].pio_frac = test.pio_frac;  
                        top10[pos].spur_off = spur_off_hz;  
                        top10[pos].spur_lvl = frac_spur_level_db(test.pio_int,  
                                                                 test.pio_frac);  
                        top10[pos].forbidden = frac_forbidden;  
                        top10[pos].clean = candidate_clean;  
                    }  
#endif  
  
                    // === АРБИТРАЖ ===  
                    // Вето по запретному поясу FRAC8: кандидат с simple_frac  
                    // или спуром < vhf_SPUR_MIN_OFFSET_HZ не может выиграть,  
                    // если существует хотя бы один незапретный кандидат.  
                    // Реализуем как доминирующий штраф — заодно сохраняется  
                    // fallback, если ВСЕ кандидаты запретные.  
                    uint64_t arb_metric = current_dds_metric;  
                    if (frac_forbidden) arb_metric += (1ULL << 40);  
                    // frac=0 с остаточным dds_step — близкий idle-тон DDS/MASH,  
                    // который ФНЧ НЕ снимает (отстройка ~единицы кГц из-за  
                    // кварцевой коррекции — точного целого попадания нет).  
                    // Штраф строго выше запретного пояса FRAC8 (2^42 > 2^40),  
                    // чтобы любой дробный кандидат с фильтруемым спуром побеждал.  
                    // frac=0 && step!=0 — чистый узел с остатком квантования;    
                    // без дизера остаток не применяется, штрафа нет.    
  
                    bool prefer = (arb_metric < min_dds_metric) ||  
                                  (arb_metric == min_dds_metric &&  
                                   clk_sys_hz > best_pll.clk_sys_hz);  
  
                    if (prefer) {    
                        best_forbidden  = frac_forbidden;    
                        min_dds_metric  = arb_metric;    
    
                        best_pll.fbdiv          = fbdiv;    
                        best_pll.p1             = p1;    
                        best_pll.p2             = p2;    
                        best_pll.refdiv         = refdiv;    
                        best_pll.clk_sys_hz     = clk_sys_hz;    
                        best_pll.vsel           = (uint32_t)vsel_for(clk_sys_hz);    
                        best_pll.is_oc          = (clk_sys_hz > vhf_CLK_SYS_NOMINAL_HZ);    
                        best_pll.clk_sys_div_q8 = 256;   // делитель 1.0 — без дробного    
                    }    
                }  
            }  
        }  
    }  

    // === ПРОХОД 2: дробный CLK_SYS_DIV (24.8) ===  
    // pll_out = VCO/(p1·p2) может быть выше лимита clk_sys —  
    // делитель D = int.frac8 опускает его до нужной clk_sys.  
    // Для pio_int=1 цель: clk_sys = 2·f → D = pll_out/(2·f).  
    {  
        uint64_t f2 = 2ULL * target_frequency_hz;   // нужная clk_sys при int=1  
        for (uint32_t refdiv = 1; refdiv <= 3; refdiv++) {  
            uint64_t ref_hz = crystal_hz / refdiv;  
            for (uint32_t p1 = 2; p1 <= 7; p1++) {  
                for (uint32_t p2 = 1; p2 <= 7; p2++) {  
                    if (p1 < p2) continue;  
                    uint32_t pdiv_total = p1 * p2;  
                    for (uint32_t fbdiv = 16; fbdiv <= 320; fbdiv++) {  
                        uint64_t vco_hz = ref_hz * fbdiv;  
                        if (vco_hz < 750000000ULL) continue;    
                        if (vco_hz > 1600000000ULL) continue; // VCO в доказанном  
                                                              // диапазоне SDK:  
                                                              // выше — LOCK не  
                                                              // гарантирован  
                        uint64_t pll_out = vco_hz / (uint64_t)pdiv_total;    
                        if (pll_out < f2) continue;          // D < 1.0 нельзя    
                        if (pll_out > f2 * 256ULL) continue; // D > 256 — вне диапазона    
                        if (pll_out > 800000000ULL) continue; // высокий pll_out:    
                                                              // глитч при переключении  
                                                              // + джиттер делителя  
  
                        // Совместный перебор: pio_frac 0..255 × d_q8.    
                        // f = pll_out·65536 / (2·d_q8·(256+pf)); для каждого pf    
                        // берём ближайший d_q8 и считаем ФАКТИЧЕСКУЮ ошибку —    
                        // метрика дизера неприменима (dds_step не работает).    
                        uint64_t best_err = UINT64_MAX;    
                        uint32_t best_dq8 = 0;    
                        for (uint32_t pf = 0; pf < 256; pf++) {    
                            uint64_t need = f2 * (256ULL + pf) / 256ULL;   // clk_eff для pio=1+pf/256    
                            if (need == 0) continue;    
                            uint64_t d_q8 = (pll_out * 256ULL + need / 2) / need;    
                            if (d_q8 < 256u || d_q8 > 0xFFFFFFu) continue;    
                            uint64_t clk_eff = (pll_out * 256ULL) / d_q8;    
                            if (clk_eff < min_allowed_clk || clk_eff > clk_limit) continue;    
                            // f_act = clk_eff / (2·(1+pf/256)) = clk_eff·128/(256+pf)    
                            uint64_t f_act = (clk_eff * 128ULL) / (256ULL + pf);    
                            uint64_t err = (f_act > (uint64_t)target_frequency_hz)    
                                         ? f_act - target_frequency_hz    
                                         : (uint64_t)target_frequency_hz - f_act;    
                            if (err < best_err) { best_err = err; best_dq8 = (uint32_t)d_q8; }    
                        }    
                        if (best_dq8 == 0) continue;    
    
                        uint64_t clk_eff = (pll_out * 256ULL) / best_dq8;    
                        // arb: ошибка в Гц << 20 (та же шкала, что в метрике)    
                        // + тай-брейкер за дробную часть clkdiv    
                        uint64_t arb = best_err * 1048576ULL    
                                     + (((best_dq8 & 0xFFu) != 0) ? 1000000ULL : 0);    
    
                        if (arb < min_dds_metric) {      
                            min_dds_metric          = arb;    
                            best_pll.fbdiv          = fbdiv;    
                            best_pll.p1             = p1;    
                            best_pll.p2             = p2;    
                            best_pll.refdiv         = refdiv;    
                            best_pll.clk_sys_hz     = clk_eff;    
                            best_pll.vsel           = (uint32_t)vsel_for(clk_eff);    
                            best_pll.is_oc          = (clk_eff > vhf_CLK_SYS_NOMINAL_HZ);    
                            best_pll.clk_sys_div_q8 = best_dq8;    
                        }    
                    }  
                }  
            }  
        }  
    }  

#if vhf_PLL_DEBUG  
    Serial.printf("[PLLDBG] frac0: seen=%lu", (unsigned long)n_frac0_seen);  
    if (n_frac0_seen) {  
        Serial.printf("  best: clk=%lu kHz refdiv=%lu fbdiv=%lu p1=%lu p2=%lu metric=%lu\n",    
                      (unsigned long)(best_frac0_clk / 1000ULL),    
                      (unsigned long)best_frac0_refdiv,  
                      (unsigned long)best_frac0_fbdiv,  
                      (unsigned long)best_frac0_p1,  
                      (unsigned long)best_frac0_p2,  
                      (unsigned long long)best_frac0_metric);  
    } else {  
        Serial.printf("  (нет frac=0-кандидатов на этой сетке)\n");  
    }  
#endif  
  
    // === ЗАЩИТА ОТ ПУСТОГО СКАНА: встаём на макс. доказанный clk ===  
    if (n_arbit == 0) {  
        // Ищем наивысший clk_sys <= паспортного лимита с валидными делителями.  
        // Границы VCO те же, что в основном скане (750 МГц .. паспорт).  
        uint64_t fb_clk_target = vhf_effective_clk_max();   // доказанный потолок clk  
        uint64_t best_fb_clk   = 0;  
        VhfPllConfig fb_pll     = best_pll;                 // стартуем с дефолта 133M  
  
        for (uint32_t refdiv = 1; refdiv <= 3; refdiv++) {  
            uint64_t ref_hz = crystal_hz / refdiv;  
            for (uint32_t p1 = 2; p1 <= 7; p1++) {  
                for (uint32_t p2 = 1; p2 <= 7; p2++) {  
                    if (p1 < p2) continue;  
                    uint32_t pdiv_total = p1 * p2;  
                    for (uint32_t fbdiv = 16; fbdiv <= 320; fbdiv++) {  
                        uint64_t vco_hz = ref_hz * fbdiv;  
                        if (vco_hz < 750000000ULL) continue;  
                        if (vco_hz > vhf_effective_pll_max()) continue;  
                        uint64_t clk_sys_hz = vco_hz / (uint64_t)pdiv_total;  
                        if (clk_sys_hz < min_allowed_clk) continue;  
                        if (clk_sys_hz > fb_clk_target)   continue;   // не выше доказанного  
                        if (clk_sys_hz > best_fb_clk) {  
                            best_fb_clk        = clk_sys_hz;  
                            fb_pll.fbdiv       = fbdiv;  
                            fb_pll.p1          = p1;  
                            fb_pll.p2          = p2;  
                            fb_pll.refdiv      = refdiv;  
                            fb_pll.clk_sys_hz  = clk_sys_hz;  
                            fb_pll.vsel        = (uint32_t)vsel_for(clk_sys_hz);  
                            fb_pll.is_oc       = (clk_sys_hz > vhf_CLK_SYS_NOMINAL_HZ);  
                        }  
                    }  
                }  
            }  
        }  
        return (best_fb_clk > 0) ? fb_pll : best_pll;  
    }  
  
    // Страховка: лучше fallback, чем мусор.  
    if (best_pll.clk_sys_hz * 1ULL <= 0) {   // заглушка, best_pll валиден  
        return best_pll;  
    }  
  
#if vhf_PLL_DEBUG  
    // === МОДЕРНИЗИРОВАННЫЙ ВЫРАВНЕННЫЙ ВЫВОД ТАБЛИЦЫ TOP-20 ===  
    Serial.println(F("[PLLDBG]   #  |  clk_sys    |    VCO       | R |  F  | P1| P2|    Metric   | Frac | Spur_Off  |  Spur_Lvl  | Статус"));  
    Serial.println(F("[PLLDBG] -----+-------------+--------------+---+-----+---+---+-------------+------+-----------+------------+------------------"));  
  
    for (int i = 0; i < 20; i++) {  
        if (top10[i].clk == 0) break;  
  
        unsigned long long spur_k_hz = (top10[i].spur_off == UINT64_MAX) ? 0ULL : (top10[i].spur_off / 1000ULL);  
  
        const char* forbidden_str = top10[i].forbidden ? "[FORB]" : "      ";  
        const char* clean_str     = top10[i].clean     ? "       " : " [DIRTY]";  
  
        Serial.printf("[PLLDBG] [%2d] | %7lu kHz | %8lu MHz | %1u | %3lu | %1lu | %1lu | %11lu | %4u | %5lu kHz | %6ld dBc | %s%s\n",  
                i,  
                (unsigned long)(top10[i].clk / 1000ULL),  
                (unsigned long)(top10[i].vco / 1000000ULL),  
                (unsigned)top10[i].refdiv,  
                (unsigned long)top10[i].fbdiv,  
                (unsigned long)top10[i].p1,  
                (unsigned long)top10[i].p2,  
                (unsigned long long)top10[i].metric,  
                (unsigned)top10[i].pio_frac,  
                spur_k_hz,  
                (double)top10[i].spur_lvl,  
                forbidden_str,  
                clean_str);  
    }  
    Serial.println(F("[PLLDBG] -----+-------------+--------------+---+-----+---+---+-------------+------+-----------+------------+------------------"));  
  
    // Победитель: пересчёт параметров для печати  
    VhfToneParams wp;  
    vhf_pll_metric(best_pll.clk_sys_hz, target_mhz, &wp);  
    uint64_t w_spur = frac_spur_min_off_hz(wp.pio_int, wp.pio_frac,  
                                         best_pll.clk_sys_hz);  
    float w_lvl = frac_spur_level_db(wp.pio_int, wp.pio_frac);  
    Serial.printf("[PLLDBG] WINNER: clk=%.3f MHz refdiv=%lu fbdiv=%lu p1=%lu p2=%lu "  
                  "metric=%llu  int=%u frac=%u step=0x%08lX  spur_off=%llu kHz "  
                  "spur_lvl=%.1f dBc%s\n",  
                best_pll.clk_sys_hz / 1e6,  
                (unsigned long)best_pll.refdiv,  
                (unsigned long)best_pll.fbdiv,  
                (unsigned long)best_pll.p1,  
                (unsigned long)best_pll.p2,  
                (unsigned long long)min_dds_metric,  
                (unsigned)wp.pio_int, (unsigned)wp.pio_frac,  
                (unsigned long)wp.dds_step,  
                (unsigned long long)(w_spur == UINT64_MAX ? 0 : w_spur / 1000ULL),  
                (double)w_lvl,  
                best_forbidden ? " [FORBIDDEN]" : "");  
#endif  
    (void)best_forbidden;  
    return best_pll;  
}  
  
  
// === ПОТОКОБЕЗОПАСНЫЙ ПЕРЕСЧЁТ ТАБЛИЦЫ ТОНОВ ===  
static void vhf_rebuild_tone_table(uint64_t base_freq_mhz, uint64_t step_mhz) {  
    for (int i = 0; i < vfo_vhf_MAX_TONES; i++) {  
        uint64_t tone_freq_mhz = base_freq_mhz + ((uint64_t)i * step_mhz);  
        vhf_tones[i] = calculate_raw_params_mhz(current_clk_sys_hz, tone_freq_mhz);  
    }  
    // Сбросить кэш активного тона, чтобы следующая установка применила новые значения  
    current_active_tone = vhf_TONE_NONE;  
}  


// === ПРЯМОЕ ПРИМЕНЕНИЕ ПЛАНА (без повторного PLL-скана) ===  
// vfo_vhf_calc уже выбрал pll+делитель; init пересчитал бы заново и  
// дал бы ДРУГОЙ узел — двойное квантование. Здесь план -> железо 1:1.  
static bool vhf_apply_plan(uint8_t pin, const VhfPlan* plan) {  
    vhf_pin    = pin;  
    vhf_ntones = 1;  
    vhf_engine = vfo_vhf_ENGINE_SIMPLE;  
    cached_base_freq_hz = plan->snap_hz;  
    cached_step_hz      = 0.0;  
    vhf_running = false;  
  
    if (vhf_prog_loaded) {  
        pio_sm_set_enabled(vhf_pio, vhf_sm, false);  
        pio_sm_set_consecutive_pindirs(vhf_pio, vhf_sm, vhf_pin, 1, false);  
    }  
    current_active_tone = vhf_TONE_NONE;  
  
    if (vhf_spin_lock == nullptr) {  
        int lock_id = spin_lock_claim_unused(true);  
        vhf_spin_lock = spin_lock_init(lock_id);  
    }  
  
    // clk_sys строго из плана — тот, под который считался snap_hz  
    VhfPllConfig pll = plan->pll;  
    if (pll.vsel == 0 || pll.vsel < (uint32_t)VREG_VOLTAGE_1_10)  
        pll.vsel = (uint32_t)vsel_for(pll.clk_sys_hz);  
    vhf_set_clk_sys(pll, pll.vsel);  
    vhf_pll_overclock = pll;  
    vhf_clk_boosted   = true;  
  
    // PIO: программа + SM + пин в Z  
    if (!vhf_prog_loaded) {  
        vhf_offset = pio_add_program(vhf_pio, &vhf_square_program);  
        vhf_prog_loaded = true;  
    }  
    pio_sm_config c = pio_get_default_sm_config();  
    sm_config_set_wrap(&c, vhf_offset + 0, vhf_offset + 1);  
    sm_config_set_set_pins(&c, vhf_pin, 1);  
    pio_gpio_init(vhf_pio, vhf_pin);  
    pio_sm_set_consecutive_pindirs(vhf_pio, vhf_sm, vhf_pin, 1, false);  
    pio_sm_init(vhf_pio, vhf_sm, vhf_offset, &c);  
    pio_sm_set_enabled(vhf_pio, vhf_sm, true);  
  
    // Делитель — из плана, а не из пересчёта таблицы  
    vhf_tones[0] = plan->tone;  
    uint32_t div_q8 = ((uint32_t)plan->tone.pio_int << 8) | plan->tone.pio_frac;  
    vhf_pio->sm[vhf_sm].clkdiv = div_q8 << 8;  
  
    Serial.printf("[VHF] init: pin=%u clk_sys=%lu Hz (boost) clkdiv=%lu.%02lu pio=%u+%u/256 -> %lu Hz\n",    
                  vhf_pin, (unsigned long)current_clk_sys_hz,    
                  (unsigned long)(plan->pll.clk_sys_div_q8 >> 8),    
                  (unsigned long)(((plan->pll.clk_sys_div_q8 & 0xFF) * 100) / 256),    
                  (unsigned)plan->tone.pio_int, (unsigned)plan->tone.pio_frac,    
                  (unsigned long)plan->snap_hz);    
    return true;  
}  
  
// === ИНИЦИАЛИЗАЦИЯ И СТАРТ СИСТЕМЫ ===  
/**  
 * @brief Полная инициализация и запуск генератора (PLL + PIO + дизеринг).  
 *  
 * Сквозная синхронизация частотного плана: матричный автотюн PLL под  
 * целевую сетку, настройка fixed-point Q8.8 делителей PIO и 32-битного  
 * DDS-остатка строго на базе физически захваченной частоты clk_sys.  
 */  
bool vfo_vhf_init(uint8_t pin, uint32_t base_hz, double step_hz,  
                  uint8_t ntones, vfo_vhf_engine_t engine,  
                  uint32_t clk_limit_hz) {  
    if (ntones == 0 || ntones > vfo_vhf_MAX_TONES) return false;  
  
    vhf_pin    = pin;  
    vhf_ntones = ntones;  
    vhf_engine = engine;  
  
    cached_base_freq_hz = base_hz;    
    cached_step_hz      = step_hz;    
    
    // Ядро не трогаем: дизер крутится в loop1() через vhf_poll(),    
    // смену таблицы он подхватит по флагу tone_changed.    
    vhf_running = false;   // стоп-флаг на время перестройки    
    
    // Глушим выход ДО передёргивания PLL: работающий SM во время    
    // перезахвата PLL выплюнул бы меандр на съезжающей частоте.  
    if (vhf_prog_loaded) {  
        pio_sm_set_enabled(vhf_pio, vhf_sm, false);  
        pio_sm_set_consecutive_pindirs(vhf_pio, vhf_sm, vhf_pin, 1, false);  
    }  
  
    current_active_tone = vhf_TONE_NONE;  
    xorshift_state = vhf_RAND_SEED_INIT + time_us_32();  
  
    if (vhf_spin_lock == nullptr) {  
        int lock_id = spin_lock_claim_unused(true);  
        vhf_spin_lock = spin_lock_init(lock_id);  
    }  
  
    VhfPllConfig target_pll = vhf_pll_nominal;   // для диагностики ниже      
      
    // ========================================================================      
    // АРХИТЕКТУРНЫЙ АРБИТРАЖ ЧАСТОТЫ ШИНЫ      
    // ========================================================================      
    if (vhf_clk_boosted) {      
        // Boost: полный автотюн + переключение clk_sys      
        uint64_t limit = (clk_limit_hz != 0) ? (uint64_t)clk_limit_hz      
                                             : vhf_effective_clk_max();      
        if (limit > vhf_CLK_SYS_MAX_HZ) limit = vhf_CLK_SYS_MAX_HZ;      
        target_pll = vfo_vhf_find_optimal_pll(base_hz, limit);        
        if (target_pll.vsel == 0 || target_pll.vsel < (uint32_t)VREG_VOLTAGE_1_10)    
            target_pll.vsel = (uint32_t)vsel_for(target_pll.clk_sys_hz);    
        vhf_set_clk_sys(target_pll, target_pll.vsel);        
        vhf_pll_overclock = target_pll;      
    } else {      
        // Номинал: PLL не трогаем, берём фактическую clk_sys      
        current_clk_sys_hz = clock_get_hz(clk_sys);      
    }      
    
    // Конфигурация и запуск конечного автомата (State Machine) PIO    
    if (!vhf_prog_loaded) {  
        vhf_offset = pio_add_program(vhf_pio, &vhf_square_program);  
        vhf_prog_loaded = true;  
    }  
    pio_sm_config c = pio_get_default_sm_config();  
    sm_config_set_wrap(&c, vhf_offset + 0, vhf_offset + 1);  
    sm_config_set_set_pins(&c, vhf_pin, 1);  
  
    pio_gpio_init(vhf_pio, vhf_pin);  
    pio_sm_set_consecutive_pindirs(vhf_pio, vhf_sm, vhf_pin, 1, false);  // пин в Z — несущая ВЫКЛ

    pio_sm_init(vhf_pio, vhf_sm, vhf_offset, &c);  
    pio_sm_set_enabled(vhf_pio, vhf_sm, true);                          // SM крутится, выход отключён 
  
    // Привязка сетки к миллигерцам  
    vhf_base_mhz = (uint64_t)base_hz * 1000ULL;  
    vhf_step_mhz = (uint64_t)(step_hz * 1000.0);  
  
    // Синхронный потокобезопасный расчёт всей таблицы тонов  
    vhf_rebuild_tone_table(vhf_base_mhz, vhf_step_mhz);  
    vfo_vhf_set_tone(0);  
    vfo_vhf_dither_reset();         // сброс накопителей фазы MASH-дизера  

#if vhf_PLL_DEBUG  
    VhfToneParams real_base_params = vhf_tones[0];  
    Serial.printf("\n--- TG Runtime Diagnostics ---\n");  
    Serial.printf("Target Freq: %u Hz (Grid: %.2f Hz)\n", base_hz,  
                  (double)real_base_params.target_freq_chz / 100.0);  
    Serial.printf("clk_sys    : %u Hz (PLL: refdiv=%lu, fbdiv=%lu, p1=%lu, p2=%lu)\n",  
                  current_clk_sys_hz,  
                  (unsigned long)target_pll.refdiv,  
                  (unsigned long)target_pll.fbdiv,  
                  (unsigned long)target_pll.p1,  
                  (unsigned long)target_pll.p2);  
    Serial.printf("PLL CS     : 0x%08lX (refdiv=%lu)  FB=%lu  PRIM=0x%08lX\n",  
                  (unsigned long)pll_sys_hw->cs,  
                  (unsigned long)(pll_sys_hw->cs & PLL_CS_REFDIV_BITS),  
                  (unsigned long)pll_sys_hw->fbdiv_int,  
                  (unsigned long)pll_sys_hw->prim);  
    Serial.printf("PIO Regs   : INT=%u, FRAC=%u\n", real_base_params.pio_int, real_base_params.pio_frac);  
    Serial.printf("DDS Step   : 0x%08lX (%lu)  dist_to_k8=%u LSB\n",  
                (unsigned long)real_base_params.dds_step,  
                (unsigned long)real_base_params.dds_step,  
                (unsigned)dds_step_min_dist_to_k8(real_base_params.dds_step));  
    Serial.printf("-------------------------------\n");  
#endif  
  
    // Дизер-конвейер снят (vhf_poll убран из loop1): оба движка пишут    
    // clkdiv напрямую. На нечистом узле несущая встанет на грубом    
    // делителе int+frac8 — остаток dds_step не применяется.    
    {    
        uint32_t div_q8 = (vhf_tones[0].pio_int << 8) | vhf_tones[0].pio_frac;    
        vhf_pio->sm[vhf_sm].clkdiv = div_q8 << 8;    
    }    
    vhf_running = false;   // конвейера нет — флаг не взводим    
    
    // ---- Диагностика подобранной конфигурации ----  
    // newlib-nano: %f и %llu не печатаются — только целые.  
    Serial.printf("[TG] init: pin=%u ntones=%u engine=%u clk_sys=%lu Hz%s\n",  
                  vhf_pin, vhf_ntones, (unsigned)vhf_engine,  
                  (unsigned long)current_clk_sys_hz,  
                  vhf_clk_boosted ? " (boost)" : " (nominal)");  
    if (vhf_clk_boosted) {  
        uint32_t vco_hz = (uint32_t)((uint64_t)target_pll.fbdiv  
                          * vhf_calibrated_xosc_hz() / target_pll.refdiv);  
        Serial.printf("[TG] pll: refdiv=%lu fbdiv=%lu p1=%lu p2=%lu vco=%lu Hz\n",  
                      (unsigned long)target_pll.refdiv,  
                      (unsigned long)target_pll.fbdiv,  
                      (unsigned long)target_pll.p1,  
                      (unsigned long)target_pll.p2,  
                      (unsigned long)vco_hz);  
    }  
    Serial.printf("[TG] base=%lu Hz step=%lu.%02lu Hz dither_mask=0x%02lX\n",  
                  (unsigned long)cached_base_freq_hz,  
                  (unsigned long)cached_step_hz,  
                  (unsigned long)(cached_step_hz * 100.0) % 100UL,  
                  (unsigned long)vhf_frac_dither_mask);  
    for (uint8_t i = 0; i < vhf_ntones; i++) {  
        double f = vfo_vhf_actual_hz(i);  
        Serial.printf("[TG] tone%u: pio_int=%u pio_frac=%u dds_step=0x%08lX -> %lu.%03lu Hz\n",  
                      i,  
                      (unsigned)vhf_tones[i].pio_int,  
                      (unsigned)vhf_tones[i].pio_frac,  
                      (unsigned long)vhf_tones[i].dds_step,  
                      (unsigned long)f,  
                      (unsigned long)((f - (double)(unsigned long)f) * 1000.0));  
    }  
    return true;  
}  
  
  
// === ОБСЛУЖИВАНИЕ ТОНОВ ===  
  
void vfo_vhf_set_narrowband(bool on) {  
    uint32_t save = spin_lock_blocking(vhf_spin_lock);  
    vhf_narrowband_mode = on ? 1u : 0u;  
    spin_unlock(vhf_spin_lock, save);  
}  
  
/**  
 * @brief Мгновенная смена активного тона частотной сетки (FSK-переход).  
 *  
 * Перезагружает параметры PIO-делителя и DDS-шаг для движка дизеринга  
 * без разрыва фазы несущей: изменение применяется на следующей итерации  
 * модулятора, а не мгновенной записью в регистр `clkdiv`.  
 */  
void __not_in_flash_func(vfo_vhf_set_tone)(uint8_t tone_index) {  
    if (tone_index >= vfo_vhf_MAX_TONES) return;  
    if (tone_index == current_active_tone) return;  
  
    uint32_t save = spin_lock_blocking(vhf_spin_lock);  
    target_pio_int   = vhf_tones[tone_index].pio_int;  
    target_pio_frac8 = vhf_tones[tone_index].pio_frac;  
    dds_step         = vhf_tones[tone_index].dds_step;  
  
    // Маску выбираем здесь же, в атомарной сессии — чтобы Core1 прочитал  
    // консистентный снимок (int/frac/step/mask) в одном захвате лока.  
    // Глубина FRAC-дизера по величине делителя: ±N единиц FRAC-байта  
    // — это относительная ФМ-глубина ~mask/(256·int). На малых int  
    // (ВЧ-диапазоны) даже ±1 поднимает ближнюю юбку — выключаем.  
    if (vhf_narrowband_mode) {  
        vhf_frac_dither_mask = 0x00u;  // узкая полоса: дизер выключен — чистые линии  
    } else if (target_pio_int >= 38) {  
        vhf_frac_dither_mask = 0x03u;  // ±3  (НЧ: int 38+)  
    } else if (target_pio_int >= 19) {  
        vhf_frac_dither_mask = 0x01u;  // ±1  (СЧ: int 19–37)  
    } else {  
        vhf_frac_dither_mask = 0x00u;  // off (ВЧ: int ≤18)  
    }  
  
    // Накопители НЕ сбрасываем: переход тонов фазово-непрерывный,  
    // спектрального всплеска на границах символов нет.  
    tone_changed    = true;        // ← поднимаем флаг последним  
    spin_unlock(vhf_spin_lock, save);  
  
    current_active_tone = tone_index;  
  
    // Core 1 не участвует — делитель пишем сразу в любом режиме    
    uint32_t div_q8 = (vhf_tones[tone_index].pio_int << 8) |    
                      vhf_tones[tone_index].pio_frac;    
    vhf_pio->sm[vhf_sm].clkdiv = div_q8 << 8;    
}  
  
/**  
 * @brief Полный сброс состояния MASH-дизера и накопителей фазы.  
 * Вызывается только при (пере)инициализации и после перестройки  
 * таблицы/clk_sys. НЕ вызывать при манипуляции тонов внутри передачи.  
 */  
void __not_in_flash_func(vfo_vhf_dither_reset)(void) {  
    uint32_t save = spin_lock_blocking(vhf_spin_lock);  
    dither_reset_pending = true;   // Core 1 обнулит локальные накопители  
    spin_unlock(vhf_spin_lock, save);  
}  
  
/**  
 * @brief Ключ передатчика: коммутирует направление выходного пина PIO.  
 * true  — пин в режим выхода (несущая в эфире),  
 * false — пин в Z-состояние (вход).  
 */  
void __not_in_flash_func(vfo_vhf_key)(bool on) {  
    pio_sm_set_consecutive_pindirs(vhf_pio, vhf_sm, vhf_pin, 1, on);  
}  
  
/** @brief Блокирующее ожидание слота символа, мкс. */  
void vfo_vhf_wait_us(uint32_t us) {  
    busy_wait_us(us);  
}  
  
/**  
 * @brief Фактическая частота тона после квантования делителей, Гц.  
 * f = clk_sys / (2 · (int + frac/256 + dds_effect)), где дизерный  
 * остаток в среднем добавляет dds_step/2^32 к дробной части.  
 */  
double vfo_vhf_actual_hz(uint8_t tone_index) {  
    if (tone_index >= vhf_ntones) return 0.0;  
    VhfToneParams p = vhf_tones[tone_index];  
    // дизер снят: реальная частота = clk/(2·(int+frac/256)), остаток не применяется  
    double div = (double)p.pio_int + (double)p.pio_frac / 256.0;  
    return (double)current_clk_sys_hz / (2.0 * div);  
}  
  
/** @brief Освобождение PIO SM и ядра 1. */  
void vfo_vhf_deinit(void) {    
    vhf_running = false;   // vhf_poll() в loop1() выйдет по флагу    
    if (vhf_prog_loaded) {  
        pio_sm_set_enabled(vhf_pio, vhf_sm, false);  
        pio_sm_set_consecutive_pindirs(vhf_pio, vhf_sm, vhf_pin, 1, false);  
        pio_remove_program(vhf_pio, &vhf_square_program, vhf_offset);  
        vhf_prog_loaded = false;  
    }  
    if (vhf_spin_lock) {  
        spin_lock_unclaim(spin_lock_get_num(vhf_spin_lock));  
        vhf_spin_lock = nullptr;  
    }  
    current_active_tone = vhf_TONE_NONE;  
}

// === ПУБЛИЧНЫЙ API УКВ-ГЕНЕРАТОРА ===  
  
VhfPlan vfo_vhf_calc(uint32_t freq_hz) {  
    VhfPlan p; memset(&p, 0, sizeof(p));  
    if (freq_hz < VHF_FREQ_MIN_HZ || freq_hz > VHF_FREQ_MAX_HZ) return p;  
  
    uint64_t target_mhz = (uint64_t)freq_hz * 1000ULL;  
    p.pll = vfo_vhf_find_optimal_pll(freq_hz, vhf_effective_clk_max());  
    // метрика вернёт параметры тона:  
    VhfMetricBreakdown brk;  
    vhf_pll_metric_verbose(p.pll.clk_sys_hz, target_mhz, &brk, &p.tone);  
  
    // Реальная достижимая частота: дизер снят, dds_step НЕ применяется —  
    // несущая встанет на грубом делителе int + frac/256.  
    double div = (double)p.tone.pio_int + (double)p.tone.pio_frac / 256.0;    
    double f_snap = (div > 0.0) ? (double)p.pll.clk_sys_hz / (2.0 * div) : 0.0;    
    // clk_sys_hz в плане уже эффективная (pll_out/D) — делитель учтён в скане    
    p.snap_hz = (uint32_t)lrint(f_snap);  
    p.err_mhz = (int32_t)lrint((f_snap - (double)freq_hz) * 1000.0);  
    p.clean   = (p.tone.pio_frac == 0 && p.pll.clk_sys_div_q8 == 256);    
    // clk_sys < 2·f → даже D=1 не вытянет несущую: скан уперся в лимит  
    p.valid   = (p.pll.clk_sys_hz >= 2ULL * freq_hz);  
    return p;  
}  
  
bool vfo_vhf_tune(uint8_t pin, uint32_t freq_hz) {  
    VhfPlan p = vfo_vhf_calc(freq_hz);  
    if (!p.valid) return false;  
    // Притяжка к ближайшей достижимой частоте: init встаёт на snap_hz,  
    // чтобы таблица тонов и логи показывали реальную несущую.  
    if (p.snap_hz != freq_hz) {  
        Serial.printf("[VHF] притяжка: %lu Hz -> %lu Hz (err %+ld Hz)%s\n",  
                      (unsigned long)freq_hz,  
                      (unsigned long)p.snap_hz,  
                      (long)(p.err_mhz / 1000),  
                      p.clean ? "" : "  (!CLEAN)");  
    }  
    // План -> железо напрямую: init пересчитал бы PLL заново и дал  
    // другой узел (двойное квантование — snap в логе != факт).  
    return vhf_apply_plan(pin, &p);  
}  
  
void vfo_vhf_off(void) {  
    vfo_vhf_key(false);  
    vfo_vhf_clk_boost_exit();  
    vfo_vhf_deinit();  
}  
  
double vfo_vhf_carrier_hz(void) { return vfo_vhf_actual_hz(0); }   // не перегружать имя — иначе ambiguity  
bool   vfo_vhf_running(void)    { return vhf_running; }  
