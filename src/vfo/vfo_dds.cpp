// ============================================================================  
// vfo_dds.cpp — бэкенд PIO-DDS под контракт VfoEngine (спецификация V2.3)  
// Владеет жизненным циклом tonegen: boost clk_sys, парковка Core 1,  
// восстановление PIO. power.cpp внутреннее устройство DDS не знает.  
// ============================================================================  
  
#include "vfo_iface.h"  
#include "tonegen.h"  
#include "../trx/core_sync.h"  
#include "../diagnostics.h"  
#include "../beacon_state.h"  
#include "../storage/config_parser.h"   // hw_cfg  
#include "../storage/flash_store.h"     // HwPassport, flash_store_passport()  

extern HwConfig hw_cfg;  
  
// ----------------------------------------------------------------------------  
// Состояние бэкенда  
// ----------------------------------------------------------------------------  
static bool     s_initialized = false;  
static bool     s_boosted     = false;   // clk_sys поднят под DDS  
static bool     s_grid_ok     = false;  
static uint8_t  s_ntones      = 0;  
static uint64_t s_base_mHz    = 0;  
static uint64_t s_step_mHz    = 0;  
static uint32_t s_clk_target_hz = 0;     // целевая clk_sys для boost (из паспорта)  
  
// ----------------------------------------------------------------------------  
// Хуки парковки Core 1 — сильные версии слабых из core_sync.cpp.  
// MASH-дизер крутится на Core 1: перед парковкой (Flash/PLL) его надо  
// остановить, после — перезапустить, если DDS активен.  
// ----------------------------------------------------------------------------  
void core1_park_stop_hook(void) {  
  // Текущая реализация tonegen: Core 1 обслуживает дизер-конвейер.  
  // Остановка = флаг внутри tonegen (если предусмотрен) либо  
  // безопасный пропуск — дизер просто не обновляет FIFO во время  
  // парковки, PIO продолжает по последнему тюнинг-слову.  
  // При появлении tonegen_dither_pause() — вызвать здесь.  
}  
  
void core1_park_start_hook(void) {  
  // Симметричный перезапуск после отпускания Core 1.  
}  
  
// ----------------------------------------------------------------------------  
// VfoEngine: init  
// ----------------------------------------------------------------------------  
static bool dds_init(void) {  
  if (hw_cfg.pin_freq_out < 0) {  
    diag_event(EV_VFO_NONE, 1);          // пин ВЧ не назначен  
    return false;  
  }  
  
  // Потолок разгона — из аппаратного паспорта (OCTEST, −3%).  
  // 0 = автотюн PLL сам подберёт clk_sys (матричный поиск).  
  uint32_t clk_limit = 0;    
  const HwPassport* pp = flash_store_passport();    
  if (pp && pp->clk_sys_max_hz > 0) clk_limit = pp->clk_sys_max_hz;    
  
  // Лимиты разгона — в tonegen до любого boost-вызова    
  if (clk_limit > 0)    
    tonegen_set_clock_limits(clk_limit, pp->pll_vco_max_hz);    
  if (pp && pp->xosc_corr_ppb != 0)    
    tonegen_set_xosc_corr_ppb(pp->xosc_corr_ppb);    
  
  // Инициализация без сетки — реальные base/step придут в prepare_grid.  
  // Здесь только резерв PIO/SM и статических ресурсов.  
  if (!tonegen_init((uint8_t)hw_cfg.pin_freq_out,  
                    1000000,              // база-заглушка 1 МГц  
                    31.25,                // шаг-заглушка  
                    4,                    // 4 тона-заглушка  
                    TONEGEN_ENGINE_DITHER,  
                    clk_limit)) {  
    diag_count_vfo_error(VFO_BACKEND_DDS);  
    return false;  
  }  
  
  s_initialized = true;  
  return true;  
}  
  
// ----------------------------------------------------------------------------  
// VfoEngine: prepare_grid — валидация + предвычисление сетки  
// ----------------------------------------------------------------------------  
static bool dds_prepare_grid(uint64_t base_mHz, uint64_t step_mHz,  
                             uint8_t ntones) {  
  if (!s_initialized) return false;  
  if (ntones == 0 || ntones > 16) return false;  
  if (base_mHz == 0 || step_mHz == 0) return false;  
  
  // Верхний тон должен оставаться в рабочем диапазоне DDS/PLL  
  uint64_t top_mHz = base_mHz + step_mHz * (ntones - 1);  
  if (top_mHz / 1000ULL > 60000000ULL) {   // >60 МГц — вне разумного для КВ-маяка  
    return false;  
  }  
  
  // Переинициализация tonegen под реальную сетку.  
  // tonegen_init идемпотентен: пересобирает таблицу тюнинг-слов.  
  uint32_t clk_limit = 0;  
  const HwPassport* pp = flash_store_passport();  
  if (pp && pp->clk_sys_max_hz > 0) clk_limit = pp->clk_sys_max_hz;  
  s_clk_target_hz = clk_limit;  
  
  double base_hz = (double)base_mHz / 1000.0;  
  double step_hz = (double)step_mHz / 1000.0;  
  
  if (!tonegen_init((uint8_t)hw_cfg.pin_freq_out,  
                    (uint32_t)(base_hz + 0.5),  
                    step_hz, ntones,  
                    TONEGEN_ENGINE_DITHER, clk_limit)) {  
    diag_count_vfo_error(VFO_BACKEND_DDS);  
    return false;  
  }  
  
  s_base_mHz = base_mHz;  
  s_step_mHz = step_mHz;  
  s_ntones   = ntones;  
  s_grid_ok  = true;  
  return true;  
}  
  
// ----------------------------------------------------------------------------  
// VfoEngine: start / stop  
// ----------------------------------------------------------------------------  
static bool dds_start(void) {  
  if (!s_grid_ok) return false;  
  
  // Подъём clk_sys под DDS — ТОЛЬКО отсюда (владелец жизненного цикла).  
  // Внутри: парковка Core 1 через core_sync → смена PLL → отпускание.  
  if (!s_boosted) {    
    // Аргумент — целевая ВЧ-частота (тон 0), НЕ лимит clk_sys:    
    // автотюн внутри подбирает оптимальный PLL под неё,    
    // ограниченный tg_effective_clk_max() (паспорт/дефолт).    
    tonegen_clk_boost_enter((unsigned int)(s_base_mHz / 1000ULL));    
    s_boosted = true;    
  }    
  
  tonegen_set_tone(0);      // несущая = тон 0  
  tonegen_key(true);        // пин ВЧ → выход  
  return true;  
}  
  
static void dds_stop(void) {  
  tonegen_key(false);       // пин ВЧ → Z-состояние, тишина гарантирована  
  // Boost НЕ снимаем здесь: между кадрами сеанса частота нужна стабильной.  
  // Снятие — в dds_release() при уходе из TX-цикла (см. ниже).  
}  
  
// ----------------------------------------------------------------------------  
// VfoEngine: set_tone — мгновенно, фазово-непрерывно (PIO)  
// ----------------------------------------------------------------------------  
static bool dds_set_tone(uint8_t idx) {  
  if (!s_grid_ok || idx >= s_ntones) return false;  
  tonegen_set_tone(idx);    // аппаратное переключение, дедлайн не нужен  
  return true;  
}  
  
// ----------------------------------------------------------------------------  
// VfoEngine: poll / is_ready / actual_mHz  
// ----------------------------------------------------------------------------  
static void dds_poll(void) {  
  // У DDS нет фоновой работы на Core 0 — пусто.  
}  
  
static bool dds_is_ready(void) {  
  // DDS готов, если инициализирован и сетка построена.  
  // Аппаратного «пинга» у PIO нет; потеря готовности = сбой boost.  
  return s_initialized && s_grid_ok;  
}  
  
static uint64_t dds_actual_mHz(void) {  
  // Фактическая частота тона 0 после PLL-автотюна.  
  // tonegen хранит достигнутый clk_sys; точное значение — из его отчёта.  
  // Пока возвращаем запрошенную базу (уточнить по tonegen API при переносе).  
  return s_base_mHz;  
}  
  
// ----------------------------------------------------------------------------  
// Снятие boost при полном уходе из TX-цикла (вызывает power.cpp через vfo)  
// ----------------------------------------------------------------------------  
void vfo_dds_release(void) {  
  if (s_boosted) {  
    tonegen_key(false);  
    tonegen_clk_boost_exit();   // clk_sys → номинал, VREG → default  
    s_boosted = false;  
  }  
}  
  
// ----------------------------------------------------------------------------  
// Таблица бэкенда  
// ----------------------------------------------------------------------------  
static const VfoEngine s_dds_engine = {  
  .init         = dds_init,  
  .prepare_grid = dds_prepare_grid,  
  .start        = dds_start,  
  .stop         = dds_stop,  
  .set_tone     = dds_set_tone,  
  .poll         = dds_poll,  
  .is_ready     = dds_is_ready,  
  .actual_mHz   = dds_actual_mHz,  
};  
  
const VfoEngine* vfo_engine_dds(void) { return &s_dds_engine; }  
