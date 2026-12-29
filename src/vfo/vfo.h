#pragma once  
// ============================================================================  
// src/vfo/vfo.h — менеджер бэкендов ВЧ-генератора  
// Выбор по таблице устройств + SET.TXT [VFO]=AUTO|DDS|SI5351;  
// runtime-откат при ошибке; единая точка vfo_tone()/vfo_key() для модов.  
// ============================================================================  
  
#include "vfo_iface.h"  
    
// ----------------------------------------------------------------------------    
// DDS-топология клоков — фиксируется в setup() по PIN_FREQ_OUT из SET.TXT,    
// далее read-only. Движки несовместимы на лету (pll_sys/pll_usb в    
// противоположных ролях), смена класса пина -> ребут.    
// ----------------------------------------------------------------------------    
enum DdsTopology : uint8_t {    
  DDS_TOPO_GPOUT = 0,   // pll_sys=192 фикс, pll_usb -> clk_gpout RF-синтез    
  DDS_TOPO_PIO,         // pll_usb=48 -> периферия, pll_sys -> PIO автотюн    
  DDS_TOPO_NONE         // DDS off (PIN_FREQ_OUT=-1), только Si5351    
};    
extern DdsTopology active_topology;


// ----------------------------------------------------------------------------  
// API  
// ----------------------------------------------------------------------------  
  
// Инициализация менеджера: выбор бэкенда по cfg->vfo_backend и  
// фактическому наличию устройств (device_SI из DEVICES.TBL).  
// AUTO: Si5351 если найден и пинг прошёл, иначе DDS.  
// Возвращает id выбранного бэкенда (VFO_BACKEND_NONE — оба недоступны).  
uint8_t vfo_init(void);  
  
// Подготовка сетки тонов на активном бэкенде (мГц).  
bool vfo_prepare_grid(uint64_t base_mHz, uint64_t step_mHz, uint8_t ntones,  
                      bool allow_snap = true);
  
// Ключ передатчика: true = излучаем (тон 0), false = тишина.  
bool vfo_key(bool on);  
bool vfo_is_keyed(void);
  
// Смена тона. false → вызывающий обязан beacon_request_tx_stop(TX_STOP_VFO_ERROR).  
bool vfo_tone(uint8_t idx);  
  
// Сервисный тик из loop().  
void vfo_poll();  
  
// Активный бэкенд (VFO_BACKEND_*).  
uint8_t vfo_active_backend();  
  
// Готовность активного генератора.  
bool vfo_is_ready();  
  
// Runtime-откат: активный бэкенд умер → попытка перейти на другой.  
// Начатый кадр НЕ продолжается на новом генераторе (спецификация V2.3):  
// возвращает true только если резервный бэкенд поднялся; кадр уже  
// остановлен вызывающим через TX_ABORT.  
bool vfo_fallback();  

void vfo_si5351_set_deadline(uint64_t t_us);  // граница символа для Si5351

// Узкополосный режим (MFSK/RTTY): дизер выключен.
// Для DDS-бэкендов (GPOUT/PIO) — отключает MASH; для Si5351 — no-op.
void vfo_set_narrowband(bool on);

// Глобальная инверсия тонов (0..ntones-1 -> ntones-1..0) для всех многотоновых мод (LSB).
void vfo_set_reverse(bool on);
bool vfo_get_reverse(void);
