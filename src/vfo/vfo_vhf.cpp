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
 *  Ограничение: JTTY-сетка на 2 м невозможна. Модуль — для CW/несущей.  
 * ============================================================================  
 */  
  
#include "vfo_vhf.h"
#include "../watchdog.h"   // wd_report — канал MAIN_LOOP при долгом переборе  

#include "hardware/pio.h"  
#include "hardware/clocks.h"  
#include "hardware/pll.h"  
#include "hardware/sync.h"  
#include "hardware/timer.h"  
#include "hardware/vreg.h"
#include "hardware/watchdog.h"
#include "hardware/structs/ssi.h"  
#include "hardware/structs/pll.h"
#include <math.h>
#include <string.h>

// ============================================================================  
// ПРОТОТИПЫ ВНУТРЕННИХ ФУНКЦИЙ ФАЙЛА  
// ============================================================================ 

static uint64_t frac_spur_min_off_hz(uint16_t pio_int, uint8_t pio_frac, uint64_t clk_sys_hz);
  
// Структура детальной калькуляции штрафов  
struct VhfMetricBreakdown {    
    uint32_t raw_step;    
    uint32_t frac;    
    uint32_t ctz_val;    
    uint64_t ctz_penalty;    
    uint64_t clk_penalty;    
    uint64_t spur_power_pen;   // аналитическая цена уровня FRAC8-спура (∝ A/D² + prox³)    
    uint64_t total_metric;    
};    

// Глобальные профили тактирования  
// 133 МГц: XOSC 12 МГц /1 *133 = VCO 1596 МГц, /6/2 = 133 МГц — валидно по даташиту  
VhfPllConfig vhf_pll_nominal   = { 133, 1, 6, 2, 133000000ULL, (uint32_t)VREG_VOLTAGE_DEFAULT, false, 1, 256 };        
  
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

// Состояние генератора  
static PIO      vhf_pio = pio0;  
static uint     vhf_sm = 0;  
static uint     vhf_offset = 0;  
static bool     vhf_prog_loaded = false;  
static uint8_t  vhf_pin = 255;  
static bool     vhf_running = false;    

// Константы критериев оценки PLL и спуров
#define vhf_SPUR_MIN_OFFSET_HZ  1000000ULL   // запретный пояс FRAC8-спура, Гц
#define vhf_SPUR_HORIZON_HZ     3000000ULL   // спур ближе 3 МГц — штраф за уровень

// Паспортные и аппаратные лимиты
uint32_t vhf_max_clk_sys_hz = 410000000u;    // проверенный предел системной шины (410 МГц)
uint32_t vhf_max_pll_vco_hz = 4200000000u;   // VCO до 4.2 ГГц
int32_t  vhf_xosc_corr_ppb  = (int32_t)vhf_XOSC_DEFAULT_PPB;

volatile bool vhf_clk_boosted = false;

// Состояние синтезатора и кэш текущей частоты  
static uint32_t current_clk_sys_hz   = 133000000u;  // реальный номинал clk_sys после boot    
static uint32_t cached_base_freq_hz  = 30000000u;  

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


// ============================================================================  
// Разгонный блок
// ============================================================================  


// Отсоединение периферийного домена clk_peri от системной шины
static void __not_in_flash_func(detach_peripheral_clock)() {  
    clock_configure(clk_peri, 0, CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB, 48 * 1000000, 48 * 1000000);  
}  

// Определения напряжения ядра под частоту шины  
static vreg_voltage vsel_for(uint64_t clk_hz) {    
    if (clk_hz > 150000000ULL)  return VREG_VOLTAGE_1_30;  // разгон — всегда 1.30 В  
    return VREG_VOLTAGE_DEFAULT;    
}  

// Прямая установка pll_sys регистрами
// Функция ожидает захвата системной ФАПЧ (PLL) микроконтроллера RP2040, 
// настраивает её выходные пост-делители и включает выходной каскад, возвращая статус успешности операции
static bool __not_in_flash_func(vhf_set_pll_sys)(uint32_t refdiv, uint32_t fbdiv, uint32_t p1, uint32_t p2) {
    // Полностью отключаем питание PLL, VCO и пост-делителей перед сменой коэффициентов.
    // Это сбрасывает флаг PLL_CS_LOCK_BITS и защищает от сбоев при изменении fbdiv.
    pll_sys_hw->pwr = PLL_PWR_PD_BITS | PLL_PWR_VCOPD_BITS | PLL_PWR_POSTDIVPD_BITS;
    // Записываем делитель опорной частоты (REFDIV) и множитель обратной связи (FBDIV)
    pll_sys_hw->cs = refdiv & PLL_CS_REFDIV_BITS;
    pll_sys_hw->fbdiv_int = fbdiv & PLL_FBDIV_INT_BITS;
    // Включаем питание самого блока PLL и ГУН (VCO), но пост-делители пока держим выключенными
    hw_clear_bits(&pll_sys_hw->pwr, PLL_PWR_PD_BITS | PLL_PWR_VCOPD_BITS);
    // Ждём стабилизации и захвата частоты VCO (флаг LOCK) с таймаутом
    uint32_t t = 200000;  // кол-во итераций ожидания
    while (!(pll_sys_hw->cs & PLL_CS_LOCK_BITS) && --t) {
        tight_loop_contents();}
    // Если за отведённое время VCO не вышел на режим — прерываем настройку
    if (!(pll_sys_hw->cs & PLL_CS_LOCK_BITS)) {
        return false;}
    // Настраиваем выходные пост-делители (POSTDIV1 и POSTDIV2)
    pll_sys_hw->prim =
        ((p1 << PLL_PRIM_POSTDIV1_LSB) & PLL_PRIM_POSTDIV1_BITS) |
        ((p2 << PLL_PRIM_POSTDIV2_LSB) & PLL_PRIM_POSTDIV2_BITS);
    // Подаём питание на пост-делители — теперь сигнал подан на выход pll_sys
    hw_clear_bits(&pll_sys_hw->pwr, PLL_PWR_POSTDIVPD_BITS);
    // установка прошла успешно
    return true;
}

// Безопасное динамическое перепрограммирование pll_sys, clk_sys и напряжения vreg
static void __not_in_flash_func(vhf_set_clk_sys)(const VhfPllConfig& cfg_in, uint32_t vsel) {  
    VhfPllConfig cfg = cfg_in;  
    if (cfg.refdiv == 0) cfg.refdiv = 1;   // защита от неинициализированного поля
    // p1=1 недокументированно делит пополам на VCO < ~2.8 ГГц — отклоняем  
    if (cfg.p1 < 2 || cfg.p2 == 0) cfg = vhf_pll_nominal;
    uint32_t xosc_hz = vhf_calibrated_xosc_hz();
    // определить целевые частоты
    uint32_t target_clk_hz = (uint32_t)(((uint64_t)cfg.fbdiv * xosc_hz) / (uint64_t)(cfg.refdiv * cfg.p1 * cfg.p2));    
    uint32_t div_q8 = (cfg.clk_sys_div_q8 == 0) ? 256u : cfg.clk_sys_div_q8;    
    uint32_t clk_eff_hz = (uint32_t)((uint64_t)target_clk_hz * 256ULL / div_q8);    
    bool is_overclocking = (clk_eff_hz > current_clk_sys_hz);  
    // при разгоне поднять напряжение ядра до повышения частоты
    if (is_overclocking) {  
        vreg_set_voltage((vreg_voltage)vsel);  
        busy_wait_us(500);}
    // отвязать периферию
    detach_peripheral_clock();
    // начинаем изменение частот - отключить прерывания
    uint32_t ints_status = save_and_disable_interrupts();
    // пересадить clk_sys на кварц XOSC 12 МГц
    clock_configure(clk_sys,  
                    CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,  
                    CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,  
                    xosc_hz, xosc_hz); 

    // установить делители и перезапустить PLL; при срыве захвата — откат на номинал
    if (!vhf_set_pll_sys(cfg.refdiv, cfg.fbdiv, cfg.p1, cfg.p2)) {
        cfg = vhf_pll_nominal;
        if (cfg.refdiv == 0) cfg.refdiv = 1;
        
        target_clk_hz = (uint32_t)(((uint64_t)cfg.fbdiv * xosc_hz) / (uint64_t)(cfg.refdiv * cfg.p1 * cfg.p2));
        div_q8 = (cfg.clk_sys_div_q8 == 0) ? 256u : cfg.clk_sys_div_q8;
        clk_eff_hz = (uint32_t)((uint64_t)target_clk_hz * 256ULL / div_q8);
        vsel = vsel_for(clk_eff_hz);
        is_overclocking = (clk_eff_hz > current_clk_sys_hz);

        // Запускаем PLL на номинальных параметрах
        vhf_set_pll_sys(cfg.refdiv, cfg.fbdiv, cfg.p1, cfg.p2);
    }
    // органичитель частоты флэша
    const uint32_t FLASH_SAFE_MAX_HZ = 48000000u;
    // посчитать делитель частоты флэша под итоговую clk_eff_hz (с учётом возможного отката)
    uint32_t ssi_baud = (uint32_t)((clk_eff_hz + FLASH_SAFE_MAX_HZ - 1) / FLASH_SAFE_MAX_HZ);
    ssi_baud = (ssi_baud + 1u) & ~1u;   // округление вверх до чётного (требование SSI)
    if (ssi_baud < 2u)  ssi_baud = 2u;
    if (ssi_baud > 34u) ssi_baud = 34u;
    // установить делители шины для флэша
    ssi_hw->ssienr = 0;                 // выключить SSI — иначе baudr не запишется  
    ssi_hw->baudr  = ssi_baud;  
    ssi_hw->ssienr = 1;                 // включить обратно  
  
    // Порядок пересадки clk_sys на PLL_SYS (как в SDK clock_configure):  
    // 0) SRC -> clk_ref через glitchless-мультиплексор.  
    //    AUXSRC нельзя трогать при SRC=AUX: aux-мукс НЕ glitchless,  
    //    переключение на лету даёт выброс в clk_sys -> зависание.  
    hw_write_masked(&clocks_hw->clk[clk_sys].ctrl,  
        CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLK_REF  
            << CLOCKS_CLK_SYS_CTRL_SRC_LSB,  
        CLOCKS_CLK_SYS_CTRL_SRC_BITS);  
    // ждём, пока glitchless-мукс реально переключится  
    while (!(clocks_hw->clk[clk_sys].selected & (1u << CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLK_REF)))  
        tight_loop_contents();  
  
    // 1) AUXSRC = PLL_SYS — теперь aux-мукс не в эфире, менять безопасно  
    hw_write_masked(&clocks_hw->clk[clk_sys].ctrl,  
        CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS  
            << CLOCKS_CLK_SYS_CTRL_AUXSRC_LSB,  
        CLOCKS_CLK_SYS_CTRL_AUXSRC_BITS);  
  
    // 2) Делитель CLK_SYS (24.8) — ДО переключения SRC на aux.  
    //    clock_configure() здесь использовать нельзя: он сбрасывает div в 1.0  
    //    и пересаживает clk_sys на полный pll_out (до 800 МГц) — зависание.  
    clocks_hw->clk[clk_sys].div = div_q8;  
  
    // 3) SRC -> AUX (glitchless-мультиплексор переключится без выброса)  
    hw_write_masked(&clocks_hw->clk[clk_sys].ctrl,  
        CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX  
            << CLOCKS_CLK_SYS_CTRL_SRC_LSB,  
        CLOCKS_CLK_SYS_CTRL_SRC_BITS);  
    // ждём подтверждения переключения  
    while (!(clocks_hw->clk[clk_sys].selected & (1u << CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX)))  
        tight_loop_contents();  
  
    // ждём переключения мультиплексора (несколько тактов нового источника)  
    busy_wait_us(10);  
  
    // частоты изменены - возвращаем прерывания  
    restore_interrupts(ints_status);  
 
    // если частота снизилась (в т.ч. из-за отката на номинал) — опускаем напряжение в конце
    if (!is_overclocking) {    
        busy_wait_us(100);    
        vreg_set_voltage((vreg_voltage)vsel);    
    }
    // фиксируем актуальную частоту шины для следующих переключений
    current_clk_sys_hz = clk_eff_hz;
}  


// ============================================================================  
// МАТРИЧНЫЙ СКАН PLL для УКВ-генератора (30...150 МГц)
// ============================================================================  

// Штраф за мощность спура: pen = 2^46 · (A / D_x256²)
static uint64_t frac_spur_power_pen(uint16_t pio_int, uint8_t pio_frac) {
    if (pio_frac == 0) return 0;
    uint64_t D_x256 = (uint64_t)pio_int * 256ULL + pio_frac;
    uint64_t A      = (uint64_t)pio_frac * (256u - pio_frac);
    return ((uint64_t)A << 46) / (D_x256 * D_x256);
}

// Оценка уровня главной пары FRAC8-спуров, dBc
static float frac_spur_level_db(uint16_t pio_int, uint8_t pio_frac) {
    if (pio_frac == 0 || pio_int == 0) return -999.0f;
    float D   = (float)pio_int + (float)pio_frac / 256.0f;
    float f   = (float)pio_frac;
    float p2  = f * (256.0f - f);
    float lvl = 10.0f * log10f(p2 / (32.0f * 9.8696f * D * D));
    return lvl - 21.0f;
}

// Прецизионный расчёт параметров PIO-делителя для целевой частоты в миллигерцах (0.001 Гц)
static VhfToneParams calculate_raw_params_mhz(uint64_t clk_sys_hz, uint64_t mhz_target) {
    if (mhz_target < 30000000000ULL)  mhz_target = 30000000000ULL;
    if (mhz_target > 150000000000ULL) mhz_target = 150000000000ULL;

    uint64_t clocks_per_period = 2ULL;
    uint64_t vfo_denom = mhz_target * clocks_per_period;

    // Делитель PIO в формате 16.8: int + frac8/256
    uint64_t pio_div_fixed8 = ((clk_sys_hz * 256ULL) * 1000ULL) / vfo_denom;
    uint8_t  frac8 = (uint8_t)(pio_div_fixed8 & 0xFFu);

    VhfToneParams params;
    params.pio_int         = pio_div_fixed8 >> 8;
    params.pio_frac        = frac8;
    params.target_freq_chz = (uint32_t)(mhz_target / 1000ULL);

    if (params.pio_int < 1) {
        params.pio_int  = 1;
        params.pio_frac = 0;
    }

    uint64_t clk_sys_rem   = ((clk_sys_hz * 256ULL) * 1000ULL) % vfo_denom;
    uint64_t intermediate  = (clk_sys_rem << 16) / vfo_denom;
    uint64_t remainder_low = (clk_sys_rem << 16) % vfo_denom;

    params.dds_step = (uint32_t)((intermediate << 16) + ((remainder_low << 16) / vfo_denom));
    if (params.dds_step != 0) params.dds_step |= 1u;

    return params;
}

// Многокритериальная оценка качества точки тактирования clk_sys_hz
static uint64_t vhf_pll_metric_verbose(uint64_t clk_sys_hz, uint64_t target_mhz,
                                       VhfMetricBreakdown *b, VhfToneParams *out) {
    VhfToneParams test = calculate_raw_params_mhz(clk_sys_hz, target_mhz);
    if (out) *out = test;

    memset(b, 0, sizeof(VhfMetricBreakdown));
    b->frac     = test.pio_frac;
    b->raw_step = test.dds_step;

    if (test.pio_frac == 0 && test.dds_step == 0) {
        return 0;
    }

    uint64_t spur_off = frac_spur_min_off_hz(test.pio_int, test.pio_frac, clk_sys_hz);

    b->spur_power_pen = frac_spur_power_pen(test.pio_int, test.pio_frac);
    if (spur_off != UINT64_MAX && spur_off < vhf_SPUR_HORIZON_HZ) {
        uint64_t prox   = vhf_SPUR_HORIZON_HZ - spur_off;
        uint64_t prox_q = prox / 1024ULL;
        b->spur_power_pen += (prox_q * prox_q * prox_q) << 4;
    }
    b->total_metric += b->spur_power_pen;

    // Простые дроби FRAC8 (frac=0 — чистый узел, штрафа нет)  
    {  
        uint32_t f   = test.pio_frac;  
        uint32_t ctz = (f == 0) ? 8 : (uint32_t)__builtin_ctz(f);  
        b->ctz_val = ctz;  
        if (f != 0 && ctz >= 5) {  
            b->ctz_penalty = (1ULL << (ctz + 26)) + (1ULL << 33);  
        }  
        b->total_metric += b->ctz_penalty;  
    }  

    // Плотность тактирования для int >= 2
    if (test.pio_int >= 2) {
        const uint64_t DEN_REF = 400000000ULL * 55ULL;
        uint64_t dens = clk_sys_hz * (uint64_t)test.pio_int;
        if (dens < DEN_REF) {
            b->clk_penalty = ((DEN_REF - dens) * (1ULL << 30)) / DEN_REF;
        }
        b->total_metric += b->clk_penalty;
    }

    // Level-пенальти за мощные спуры (> -30 dBc)
    if (test.pio_frac != 0 && test.pio_int != 0) {
        float lvl_db = frac_spur_level_db(test.pio_int, test.pio_frac);
        if (lvl_db > -30.0f) {
            float over = lvl_db + 30.0f;
            uint64_t base = (uint64_t)(over * over) << 22;

            float kdist;
            if      (spur_off == UINT64_MAX)         kdist = 1.0f;
            else if (spur_off >= vhf_SPUR_HORIZON_HZ) kdist = 0.1f;
            else kdist = 1.0f - 0.9f * ((float)spur_off / (float)vhf_SPUR_HORIZON_HZ);

            uint64_t pen = (uint64_t)((double)base * kdist);
            b->spur_power_pen += pen;
            b->total_metric   += pen;
        }
    }

    // Ошибка частоты — главный критерий для CW-несущей
    {
        double div = (double)test.pio_int + (double)test.pio_frac / 256.0;
        if (div > 0.0) {
            double f_act = (double)clk_sys_hz / (2.0 * div);
            double err   = f_act - (double)target_mhz / 1000.0;
            if (err < 0.0) err = -err;
            b->total_metric += (uint64_t)(err * 1048576.0);
        }
    }

    return b->total_metric;
}


VhfPllConfig vfo_vhf_find_optimal_pll(unsigned int target_frequency_hz, uint64_t max_clk_limit) {
    uint64_t crystal_hz = vhf_calibrated_xosc_hz();
    uint64_t target_mhz = (uint64_t)target_frequency_hz * 1000ULL;

    // Границы УКВ-диапазона: 30 .. 150 МГц
    if (target_mhz < 30000000000ULL)  target_mhz = 30000000000ULL;
    if (target_mhz > 150000000000ULL) target_mhz = 150000000000ULL;

    uint64_t f_target_hz   = target_mhz / 1000ULL;
    uint64_t clk_limit     = (max_clk_limit == 0) ? vhf_effective_clk_max() : max_clk_limit;
    const uint64_t min_clk = vhf_CLK_SYS_MIN_HZ;
    const uint64_t vco_max = vhf_effective_pll_max();

    VhfPllConfig best_pll = vhf_pll_nominal;  

    uint64_t min_metric     = UINT64_MAX;
    uint32_t n_valid        = 0;

    // === ПРОХОД 1: Прямое тактирование (clk_sys_div = 1.0, без джиттера делителя) ===
    for (uint32_t refdiv = 1; refdiv <= 3; refdiv++) {
        uint64_t ref_hz = crystal_hz / refdiv;
        for (uint32_t p1 = 2; p1 <= 7; p1++) {
            for (uint32_t p2 = 1; p2 <= p1; p2++) {
                uint32_t pdiv_total = p1 * p2;
                for (uint32_t fbdiv = 16; fbdiv <= 320; fbdiv++) {
                    uint64_t vco_hz = ref_hz * fbdiv;
                    if (vco_hz < 750000000ULL || vco_hz > vco_max) continue;

                    uint64_t clk_sys_hz = vco_hz / pdiv_total;
                    if (clk_sys_hz < min_clk || clk_sys_hz > clk_limit) continue;
                    if (clk_sys_hz < 2ULL * f_target_hz) continue;

                    VhfToneParams test;
                    VhfMetricBreakdown brk;
                    uint64_t metric = vhf_pll_metric_verbose(clk_sys_hz, target_mhz, &brk, &test);
                    if (test.pio_int < 1) continue;

                    if (test.pio_int >= 2) {
                        uint64_t prod_max = (clk_limit * clk_limit) / (2ULL * f_target_hz);
                        uint64_t gate     = 4000000000ULL;
                        uint64_t cap      = (prod_max * 9ULL) / 10ULL;
                        if (gate > cap) gate = cap;
                        if (clk_sys_hz * (uint64_t)test.pio_int < gate) continue;
                    }

                    uint64_t spur_off_hz = frac_spur_min_off_hz(test.pio_int, test.pio_frac, clk_sys_hz);
                    bool simple_frac = false;
                    if (test.pio_frac != 0u && test.pio_int <= vhf_SIMPLE_FRAC_INT_MAX) {
                        uint32_t danger_zone = (test.pio_int <= 14) ? 16u : 8u;
                        for (uint32_t n = 2; n <= 4 && !simple_frac; n++) {
                            for (uint32_t k = 1; k < n; k++) {
                                uint32_t anchor = (k * 256u) / n;
                                uint32_t d = (test.pio_frac > anchor) ? (test.pio_frac - anchor) : (anchor - test.pio_frac);
                                if (d < danger_zone) { simple_frac = true; break; }
                            }
                        }
                    }

                    bool frac_forbidden = (test.pio_frac != 0u) &&
                                          ((spur_off_hz < vhf_SPUR_MIN_OFFSET_HZ) || simple_frac);
                    n_valid++;

                    uint64_t arb_metric = metric;
                    if (frac_forbidden) arb_metric += (1ULL << 40);

                    bool prefer = (arb_metric < min_metric) ||
                                  (arb_metric == min_metric && clk_sys_hz > best_pll.clk_sys_hz);

                    if (prefer) {
                        min_metric              = arb_metric;
                        best_pll.refdiv         = refdiv;
                        best_pll.fbdiv          = fbdiv;
                        best_pll.p1             = p1;
                        best_pll.p2             = p2;
                        best_pll.clk_sys_hz     = clk_sys_hz;
                        best_pll.vsel           = (uint32_t)vsel_for(clk_sys_hz);
                        best_pll.is_oc          = (clk_sys_hz > vhf_CLK_SYS_NOMINAL_HZ);
                        best_pll.clk_sys_div_q8 = 256;
                    }
                }
            }
        }
    }

    // === ПРОХОД 2: Дробный CLK_SYS_DIV (24.8) для мелкой сетки 30..150 МГц ===
    // Используем pll_out до 800 МГц и делим на D (24.8) до clk_sys <= 410..420 МГц.
    {
        for (uint32_t refdiv = 1; refdiv <= 3; refdiv++) {
            uint64_t ref_hz = crystal_hz / refdiv;
            for (uint32_t p1 = 2; p1 <= 7; p1++) {
                for (uint32_t p2 = 1; p2 <= p1; p2++) {
                    uint32_t pdiv_total = p1 * p2;
                    for (uint32_t fbdiv = 16; fbdiv <= 320; fbdiv++) {
                        uint64_t vco_hz = ref_hz * fbdiv;
                        if (vco_hz < 750000000ULL || vco_hz > vco_max) continue;

                        uint64_t pll_out = vco_hz / pdiv_total;
                        if (pll_out < 2ULL * f_target_hz) continue;
                        if (pll_out > 800000000ULL) continue; // предел входного делителя CLOCKS

                        uint64_t best_err = UINT64_MAX;
                        uint32_t best_dq8 = 0;

                        // Перебираем pio_int = 1..4 (для 30..75 МГц позволяет работать при более высоком clk_sys)
                        for (uint32_t pint = 1; pint <= 4; pint++) {
                            uint64_t f_base = 2ULL * (uint64_t)pint * f_target_hz;
                            if (f_base > clk_limit) break;

                            for (uint32_t pf = 0; pf < 256; pf++) {
                                uint64_t need_clk = (f_base * (256ULL + pf)) / 256ULL;
                                if (need_clk > clk_limit) break;
                                if (need_clk < min_clk) continue;

                                uint64_t d_q8 = (pll_out * 256ULL + need_clk / 2ULL) / need_clk;
                                if (d_q8 < 256u || d_q8 > 0xFFFFFFu) continue;

                                uint64_t clk_eff = (pll_out * 256ULL) / d_q8;
                                if (clk_eff < min_clk || clk_eff > clk_limit) continue;
                                if (clk_eff < 2ULL * f_target_hz) continue;

                                uint64_t div_pio_x256 = (uint64_t)pint * 256ULL + pf;
                                uint64_t f_act = (clk_eff * 128ULL) / div_pio_x256;
                                uint64_t err = (f_act > f_target_hz)
                                             ? (f_act - f_target_hz)
                                             : (f_target_hz - f_act);

                                if (err < best_err) {
                                    best_err = err;
                                    best_dq8 = (uint32_t)d_q8;
                                    if (best_err == 0) break;
                                }
                            }
                            if (best_err == 0) break;
                        }

                        if (best_dq8 == 0) continue;

                        uint64_t clk_eff = (pll_out * 256ULL) / best_dq8;
                        n_valid++;

                        // Штраф (1 << 32) за дробный clk_sys_div, чтобы чистые узлы Прохода 1 имели приоритет
                        uint64_t arb = best_err * 1048576ULL
                                     + (((best_dq8 & 0xFFu) != 0) ? (1ULL << 32) : 0ULL);

                        if (arb < min_metric) {
                            min_metric              = arb;
                            best_pll.refdiv         = refdiv;
                            best_pll.fbdiv          = fbdiv;
                            best_pll.p1             = p1;
                            best_pll.p2             = p2;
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

    // === ЗАЩИТА ОТ ПУСТОГО СКАНА ===
    if (n_valid == 0) {
        uint64_t best_fb_clk = 0;
        VhfPllConfig fb_pll  = best_pll;
        for (uint32_t refdiv = 1; refdiv <= 3; refdiv++) {
            uint64_t ref_hz = crystal_hz / refdiv;
            for (uint32_t p1 = 2; p1 <= 7; p1++) {
                for (uint32_t p2 = 1; p2 <= p1; p2++) {
                    uint32_t pdiv_total = p1 * p2;
                    for (uint32_t fbdiv = 16; fbdiv <= 320; fbdiv++) {
                        uint64_t vco_hz = ref_hz * fbdiv;
                        if (vco_hz < 750000000ULL || vco_hz > vco_max) continue;
                        uint64_t clk_sys_hz = vco_hz / pdiv_total;
                        if (clk_sys_hz < min_clk || clk_sys_hz > clk_limit) continue;
                        if (clk_sys_hz > best_fb_clk) {
                            best_fb_clk           = clk_sys_hz;
                            fb_pll.refdiv         = refdiv;
                            fb_pll.fbdiv          = fbdiv;
                            fb_pll.p1             = p1;
                            fb_pll.p2             = p2;
                            fb_pll.clk_sys_hz     = clk_sys_hz;
                            fb_pll.vsel           = (uint32_t)vsel_for(clk_sys_hz);
                            fb_pll.is_oc          = (clk_sys_hz > vhf_CLK_SYS_NOMINAL_HZ);
                            fb_pll.clk_sys_div_q8 = 256;
                        }
                    }
                }
            }
        }
        return (best_fb_clk > 0) ? fb_pll : best_pll;
    }

    return best_pll;
}

// Хелпер: ближайшая к несущей FRAC8-спуровая линия среди первых 4 гармоник
// периода переполнения дробного байта для делителя D = int + frac/256.
static uint64_t frac_spur_min_off_hz(uint16_t pio_int, uint8_t pio_frac, uint64_t clk_sys_hz) {
    // Если дробная часть равна 0, деление строго целочисленное — фазовых спуров от FRAC8 нет
    if (pio_frac == 0) return UINT64_MAX;

    // Полный делитель PIO, масштабированный на 256: D_x256 = int * 256 + frac
    uint64_t div_x256 = (uint64_t)pio_int * 256ULL + pio_frac;
    if (div_x256 == 0) return UINT64_MAX;

    uint64_t best = UINT64_MAX;

    // Проверяем первые 4 гармоники частоты биений (переполнения 8-битного аккумулятора PIO)
    for (uint32_t k = 1; k <= 4; k++) {
        // Остаток по модулю 256 определяет нормированную частоту биений для k-й гармоники
        uint32_t m  = ((uint32_t)pio_frac * k) & 0xFFu;

        // Учитываем сворачивание спектра (алиасинг) относительно половины частоты тактирования:
        // расстояние до ближайшего целого кратного составляет 0..128
        uint32_t fd = (m < 256u - m) ? m : 256u - m;

        // Если fd == 0, гармоника попадает точно на несущую (или субгармонику без отстройки) — пропускаем
        if (fd == 0) continue;

        // Переводим нормированную отстройку в герцы: off = clk_sys * (fd / 256) / (D_x256 / 256)
        uint64_t off = (clk_sys_hz * (uint64_t)fd) / div_x256;

        if (off < best) {
            best = off;
        }
    }

    return best;
}

// ============================================================================
// Поиск ближайшей достижимой частоты для диапазона 144...146 МГц.
//
// Перебираются:
//   REFDIV = 1..2
//   FBDIV  = 16..320
//   POSTDIV1/2 = 2..7 / 1..POSTDIV1
//   PIO FRAC8 = 0..255
//
// Для каждой комбинации PLL и PIO FRAC8 вычисляются два ближайших
// значения делителя CLK_SYS Q8: floor(Dideal) и ceil(Dideal).
//
// Частота:
//   Fout = XOSC * FBDIV * 32768 /
//          (REFDIV * POSTDIV1 * POSTDIV2 * D_SYS_Q8 * (256 + PIO_FRAC))
//
// Все сравнения выполняются без промежуточного округления.
// ============================================================================

VhfPlan vfo_vhf_find_nearest(uint32_t target_hz,
                             uint64_t max_clk_limit)
{
    VhfPlan best = {};

    // Функция предназначена именно для 2-метрового диапазона.
    if (target_hz < 144000000ULL ||
        target_hz > 146000000ULL)
    {
        return best;
    }

    const uint64_t xosc_hz = vhf_calibrated_xosc_hz();

    // Ограничиваем частоту системной шины фактическим лимитом проекта.
    uint64_t clk_limit = (max_clk_limit == 0)
                       ? vhf_effective_clk_max()
                       : max_clk_limit;

    const uint64_t hw_clk_limit = vhf_effective_clk_max();

    if (clk_limit > hw_clk_limit)
        clk_limit = hw_clk_limit;

    const uint64_t min_clk = vhf_CLK_SYS_MIN_HZ;
    const uint64_t vco_min = 750000000ULL;
    const uint64_t vco_max = vhf_effective_pll_max();

    // В RP2040 при XOSC=12 МГц REFDIV=3 даёт 4 МГц,
    // поэтому исключаем этот вариант.
    const uint32_t refdiv_min = 1;
    const uint32_t refdiv_max = 2;

    // Поиск лучшего результата.
    bool found = false;
    bool best_clean = false;

    double best_err_hz = 1e30;   // ошибка лучшего кандидата, Гц  

    uint64_t best_sys_hz = 0;

    // Параметры PIO в диапазоне 144...146 МГц:
    // pio_int = 1, поскольку clk_sys <= 410 МГц.
    const uint32_t PIO_INT = 1;

    // Перебираем все значения дробной части PIO.
    const uint32_t PIO_FRAC_MIN = 0;
    const uint32_t PIO_FRAC_MAX = 255;

    // Делитель CLK_SYS в формате Q8.
    const uint64_t SYS_DIV_MIN_Q8 = 256ULL;
    const uint64_t SYS_DIV_MAX_Q8 = 0xFFFFFF00ULL;

    // Индикатор активности: точка каждую ~1 сек, чтобы было видно,  
    // что расчёт идёт (heartbeat на время поиска замирает — это норма).  
    uint32_t last_dot_ms = millis();  
    Serial.print(F("[VHFNEAR] поиск"));  
  
    // Перебираем допустимые конфигурации PLL.  
    for (uint32_t refdiv = refdiv_min;  
         refdiv <= refdiv_max;  
         ++refdiv)  
    {  
        // Проверка входной частоты PLL.  
        if (xosc_hz < (uint64_t)refdiv * 5000000ULL)  
            continue;  

        for (uint32_t p1 = 2; p1 <= 7; ++p1)
        {
            for (uint32_t p2 = 1; p2 <= p1; ++p2)
            {
                const uint32_t postdiv = p1 * p2;

                for (uint32_t fbdiv = 16; fbdiv <= 320; ++fbdiv)    
                {    
                    // Перебор блокирует loop(): кормим железный WDT и    
                    // отчитываемся по каналу MAIN_LOOP — иначе wd_service()    
                    // засчитает зависание (дедлайн 2 с) и устроит сброс    
                    watchdog_update();    
                    wd_report(WD_CH_MAIN_LOOP);    
    
                    // Точка раз в ~1 с — признак жизни во время перебора    
                    uint32_t now_ms = millis();    
                    if (now_ms - last_dot_ms >= 1000u) {    
                        last_dot_ms = now_ms;    
                        Serial.print('.');    
                        Serial.flush();    
                    }    
  
                    // VCO = XOSC * FBDIV / REFDIV.  
                    const uint64_t vco_num =  
                        xosc_hz * (uint64_t)fbdiv;  

                    const uint64_t vco_den = refdiv;

                    if ((double)vco_num < (double)vco_min * vco_den)  
                        continue;  
  
                    if ((double)vco_num > (double)vco_max * vco_den)  
                        continue;  

                    // Выход PLL после POSTDIV1 и POSTDIV2:
                    //
                    // PLL_OUT = pll_num / pll_den.
                    //
                    // Сохраняем точное рациональное значение.
                    const uint64_t pll_num = vco_num;
                    const uint64_t pll_den =
                        (uint64_t)refdiv * postdiv;

                    // Ограничение входа делителя CLK_SYS,
                    // соответствующее текущей реализации проекта.
                    if ((double)pll_num > 800000000.0 * pll_den)  
                        continue;  

                    // Перебор дробной части PIO.
                    for (uint32_t pf = PIO_FRAC_MIN;
                         pf <= PIO_FRAC_MAX;
                         ++pf)
                    {
                        const uint64_t pio_q8 =
                            (uint64_t)PIO_INT * 256ULL + pf;

                        // Идеальный делитель CLK_SYS Q8:
                        //
                        // Dideal =
                        // PLL_OUT * 32768 /
                        // (target * (256 + pf)).
                        //
                        // PLL_OUT = pll_num / pll_den.
                        const double ideal =  
                            (double)pll_num * 32768.0 /
                            ((double)target_hz * pll_den * pio_q8);  
  
                        const uint64_t d_floor = (uint64_t)ideal;  
                        const uint64_t d_ceil  = (uint64_t)ceil(ideal);  

                        // Достаточно проверить два ближайших
                        // целых значения делителя Q8.
                        const uint64_t candidates[2] = {
                            d_floor,
                            d_ceil
                        };

                        for (uint32_t ci = 0; ci < 2; ++ci)
                        {
                            const uint64_t dq8 = candidates[ci];

                            // Проверка допустимого делителя.
                            if (dq8 < SYS_DIV_MIN_Q8 ||
                                dq8 > SYS_DIV_MAX_Q8)
                                continue;

                            if (ci == 1 && d_ceil == d_floor)
                                continue;

                            // ------------------------------------------------
                            // Расчёт системной частоты.
                            //
                            // CLK_SYS =
                            // PLL_OUT * 256 / D_SYS_Q8.
                            // ------------------------------------------------

                            const double sys_hz =  
                                (double)pll_num * 256.0 /
                                ((double)pll_den * dq8);  
  
                            if (sys_hz < (double)min_clk ||
                                sys_hz > (double)clk_limit)  
                                continue;  
  
                            const uint64_t clk_sys_hz = (uint64_t)sys_hz;  

                            // ------------------------------------------------
                            // Расчёт выходной частоты.
                            //
                            // Fout =
                            // PLL_OUT * 32768 /
                            // (D_SYS_Q8 * (256 + pf)).
                            // ------------------------------------------------

                            const double f_act =  
                                (double)pll_num * 32768.0 /
                                ((double)pll_den * dq8 * pio_q8);  
  
                            // Проверяем, что результат находится  
                            // в пределах 144...146 МГц.  
                            if (f_act < 144000000.0 || f_act > 146000000.0)  
                                continue;  
  
                            // Абсолютная ошибка, Гц  
                            const double err_hz = fabs(f_act - (double)target_hz);  

                            // ------------------------------------------------
                            // Выбор лучшей конфигурации.
                            //
                            // Сравниваем дроби без деления:
                            //
                            // err1/den1 < err2/den2
                            //
                            // iff err1*den2 < err2*den1.
                            // ------------------------------------------------

                            const bool clean =
                                (pf == 0) &&
                                ((dq8 & 0xFFULL) == 0);

                            bool prefer = false;

                            if (!found)  
                            {  
                                prefer = true;  
                            }  
                            else  
                            {  
                                if (err_hz < best_err_hz)  
                                {  
                                    prefer = true;  
                                }  
                                else if (err_hz == best_err_hz)  
                                {  
                                    // При одинаковой ошибке:
                                    // 1. Предпочитаем чистую конфигурацию.
                                    // 2. Затем меньшую частоту CLK_SYS.
                                    if (clean && !best_clean)
                                    {
                                        prefer = true;
                                    }
                                    else if (clean == best_clean &&
                                             clk_sys_hz < best_sys_hz)
                                    {
                                        prefer = true;
                                    }
                                }
                            }

                            if (!prefer)
                                continue;

                            // ------------------------------------------------
                            // Сохраняем найденный план.
                            // ------------------------------------------------

                            found = true;  
  
                            best_err_hz = err_hz;  

                            best_sys_hz = clk_sys_hz;
                            best_clean = clean;

                            best.pll.refdiv = refdiv;
                            best.pll.fbdiv = fbdiv;
                            best.pll.p1 = p1;
                            best.pll.p2 = p2;

                            best.pll.clk_sys_hz = clk_sys_hz;
                            best.pll.vsel =
                                (uint32_t)vsel_for(clk_sys_hz);

                            best.pll.is_oc =
                                (clk_sys_hz > vhf_CLK_SYS_NOMINAL_HZ);

                            best.pll.clk_sys_div_q8 =
                                (uint32_t)dq8;

                            best.tone.pio_int = PIO_INT;
                            best.tone.pio_frac = (uint8_t)pf;
                            best.tone.dds_step = 0;

                            // Фактическая частота и ошибка в Гц    
                            best.snap_hz = (uint32_t)lrint(f_act);    
                            best.err_mhz = (int32_t)lrint(    
                                f_act - (double)target_hz);   // поле хранит Гц    
  
                            // Поля для совместимости с выводом serial_cmd  
                            best.tone.target_freq_chz = target_hz;  // поле uint32 — храним Гц, не сГц    
                            best.tone.actual_hz       = f_act;  
                            best.tone.err_mhz         = best.err_mhz;  
                            best.pll.metric           =  
                                (uint64_t)llabs((long long)best.err_mhz);  
  
                            best.clean = clean;  
                            best.valid = true;  
                        }
                    }
                }
            }
        }
    }

    Serial.printf(" готово (%s)\r\n", found ? "решение найдено" : "нет решения");  
    return best;  
}  
  
// Выход из boost: возврат на vhf_pll_nominal и штатное напряжение  
void vfo_vhf_clk_boost_exit(void) {
    if (!vhf_clk_boosted) return;

    vhf_running = false;
    busy_wait_us(100);
    if (vhf_prog_loaded) {
        pio_sm_set_consecutive_pindirs(vhf_pio, vhf_sm, vhf_pin, 1, false);
    }

    vhf_set_clk_sys(vhf_pll_nominal, VREG_VOLTAGE_DEFAULT);  
    vhf_clk_boosted = false;  
}

// Прямое применение рассчитанного плана к железу
static bool vhf_apply_plan(uint8_t pin, const VhfPlan* plan) {
    vhf_pin             = pin;  
    cached_base_freq_hz = plan->snap_hz;  
    vhf_running         = false;  
  
    if (vhf_prog_loaded) {  
        pio_sm_set_enabled(vhf_pio, vhf_sm, false);  
        pio_sm_set_consecutive_pindirs(vhf_pio, vhf_sm, vhf_pin, 1, false);  
    }  

    // Установка тактовой частоты из плана
    VhfPllConfig pll = plan->pll;
    if (pll.vsel == 0 || pll.vsel < (uint32_t)VREG_VOLTAGE_1_10) {
        pll.vsel = (uint32_t)vsel_for(pll.clk_sys_hz);
    }
    vhf_set_clk_sys(pll, pll.vsel);    
    vhf_clk_boosted   = (pll.clk_sys_hz > vhf_CLK_SYS_NOMINAL_HZ);    

    // Инициализация PIO (выход пока оставляем в Z-состоянии до вызова vfo_vhf_key(true))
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

    // Запись делителя PIO из плана (формат 16.8, сдвиг << 8 в регистр CLKDIV)
    uint32_t div_q8 = ((uint32_t)plan->tone.pio_int << 8) | plan->tone.pio_frac;
    vhf_pio->sm[vhf_sm].clkdiv = div_q8 << 8;

    Serial.printf("[VHF] init: pin=%u clk_sys=%lu Hz (boost) clkdiv=%lu.%02lu pio=%u+%u/256 -> %lu Hz\n",
                  vhf_pin, (unsigned long)current_clk_sys_hz,
                  (unsigned long)(plan->pll.clk_sys_div_q8 >> 8),
                  (unsigned long)(((plan->pll.clk_sys_div_q8 & 0xFF) * 100) / 256),
                  (unsigned)plan->tone.pio_int, (unsigned)plan->tone.pio_frac,  
                  (unsigned long)plan->snap_hz);  
    vhf_running = true;  
    return true;  
}  

// Возврат реальной установленной частоты несущей
double vfo_vhf_actual_hz(uint8_t tone_index) {
    (void)tone_index;
    return (double)cached_base_freq_hz;
}

//Ключ передатчика: коммутирует направление выходного пина PIO.  
// true  — пин в режим выхода (несущая в эфире),
// false — пин в Z-состояние (вход)
void __not_in_flash_func(vfo_vhf_key)(bool on) {    
    if (!vhf_prog_loaded) return;  
    pio_sm_set_consecutive_pindirs(vhf_pio, vhf_sm, vhf_pin, 1, on);    
}    
  
  
/** @brief Освобождение PIO SM и ядра 1. */  
void vfo_vhf_deinit(void) {      
    vhf_running = false;  
    if (vhf_prog_loaded) {    
        pio_sm_set_enabled(vhf_pio, vhf_sm, false);    
        pio_sm_set_consecutive_pindirs(vhf_pio, vhf_sm, vhf_pin, 1, false);    
        pio_remove_program(vhf_pio, &vhf_square_program, vhf_offset);    
        vhf_prog_loaded = false;    
    }    
}  

// === ПУБЛИЧНЫЙ API УКВ-ГЕНЕРАТОРА ===  
  
VhfPlan vfo_vhf_calc(uint32_t freq_hz) {  
    VhfPlan p; memset(&p, 0, sizeof(p));  
    if (freq_hz < VHF_FREQ_MIN_HZ || freq_hz > VHF_FREQ_MAX_HZ) return p;  
  
    uint64_t target_mhz = (uint64_t)freq_hz * 1000ULL;  
    p.pll = vfo_vhf_find_optimal_pll(freq_hz, vhf_effective_clk_max());  

    // Заполняем параметры делителя PIO для выбранной частоты шины
    VhfMetricBreakdown brk;  
    vhf_pll_metric_verbose(p.pll.clk_sys_hz, target_mhz, &brk, &p.tone);
  
    // Реальная достижимая частота: дизер снят, dds_step НЕ применяется —  
    // несущая встанет на грубом делителе int + frac/256.  
    double div = (double)p.tone.pio_int + (double)p.tone.pio_frac / 256.0;    
    double f_snap = (div > 0.0) ? (double)p.pll.clk_sys_hz / (2.0 * div) : 0.0;    

    p.snap_hz = (uint32_t)lrint(f_snap);    
    p.err_mhz = (int32_t)lrint(f_snap - (double)freq_hz);   // поле хранит Гц    
    p.clean   = (p.tone.pio_frac == 0 && (p.pll.clk_sys_div_q8 & 0xFFu) == 0);    
    p.valid   = (p.tone.pio_int >= 1) && (p.pll.clk_sys_hz >= 2ULL * freq_hz);  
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
                      (long)p.err_mhz,    
                      p.clean ? "" : "  (!CLEAN)");    
    }  
    // План -> железо напрямую: init пересчитал бы PLL заново и дал  
    // другой узел (двойное квантование — snap в логе != факт).  
    return vhf_apply_plan(pin, &p);  
}  

// Транспорт готовых параметров в железо БЕЗ пересчёта.  
// pll и tone применяются как есть — для воспроизведения раскладки VHFNEAR.  
bool vfo_vhf_tune_raw(uint8_t pin, const VhfPllConfig* pll, const VhfToneParams* tone) {  
    if (!pll || !tone) return false;  
    if (pll->refdiv < 1 || pll->refdiv > 63) return false;  
    if (pll->fbdiv < 16 || pll->fbdiv > 320) return false;  
    if (pll->p1 < 2 || pll->p1 > 7 || pll->p2 < 1 || pll->p2 > 7) return false;  
    if (pll->clk_sys_div_q8 < 256u) return false;  
    if (tone->pio_int < 1) return false;  
  
    VhfPlan plan; memset(&plan, 0, sizeof(plan));  
    plan.pll  = *pll;  
    plan.tone = *tone;  
  
    // Диагностика: фактическая частота из переданных делителей (не меняет план)  
    uint64_t xosc    = vhf_calibrated_xosc_hz();  
    uint64_t pll_out = xosc * pll->fbdiv / ((uint64_t)pll->refdiv * pll->p1 * pll->p2);  
    uint64_t clk_eff = pll_out * 256ULL / pll->clk_sys_div_q8;  
    double   div     = (double)tone->pio_int + (double)tone->pio_frac / 256.0;  
    plan.snap_hz = (div > 0.0) ? (uint32_t)lrint((double)clk_eff / (2.0 * div)) : 0;  
    plan.err_mhz = 0;          // целевой частоты у RAW нет  
    plan.clean   = (tone->pio_frac == 0 && (pll->clk_sys_div_q8 & 0xFFu) == 0);  
    plan.valid   = true;  
  
    return vhf_apply_plan(pin, &plan);  
}  

void vfo_vhf_off(void) {  
    vfo_vhf_key(false);  
    vfo_vhf_clk_boost_exit();  
    vfo_vhf_deinit();  
}  
  
double vfo_vhf_carrier_hz(void) { return vfo_vhf_actual_hz(0); }   // не перегружать имя — иначе ambiguity  
bool   vfo_vhf_running(void)    { return vhf_running; }  

void vhf_poll(void) {
    // В УКВ-режиме MASH-дизер не используется
}