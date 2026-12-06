// src/trx/core_sync.h  
// ============================================================================  
// Единственный владелец протокола межъядерной парковки RP2040.  
// Перенесено ЦЕЛИКОМ из RP2040_radiomodem/src/trx/core_sync.h (спецификация  
// V2.3: не переизобретать — сохранить поколения, per-core PRIMASK, таймауты).  
//  
// Два направления:  
//   core_sync_park_core0() — инициатор Core 1 (PLL-окна clk_sys).  
//   core_sync_park_core1() — инициатор Core 0 (Flash erase/program,  
//                            PLL-вызовы с Core 0).  
//  
// Обслуживание — ОДНА реализация на ядро:  
//   Core 0: core_sync_poll()       — loop(), циклы ожидания.  
//   Core 1: core_sync_core1_poll() — первой строкой loop1().  
//  
// Семантика ACK: подтверждение только после сохранения IRQ, их отключения  
// и фактического входа в RAM-цикл. По освобождению IRQ восстанавливаются,  
// а не включаются безусловно.  
// ============================================================================  
#pragma once  
#include <Arduino.h>  
  
void core_sync_init(void);              // setup(), ДО запуска Core 1  
  
void core_sync_poll(void);              // Core 0: обслуживание запросов парковки  
void core_sync_core1_poll(void);        // Core 1: обслуживание + флаг готовности  
  
// Парковка Core 0. Вызов ТОЛЬКО с Core 1. timeout_us == 0 → дефолт 1 с.  
// false — отказ/таймаут (req сброшен, ядро не в неопределённом состоянии).  
bool core_sync_park_core0(uint32_t timeout_us);  
void core_sync_unpark_core0(void);  
  
// Парковка Core 1. Вызов ТОЛЬКО с Core 0. timeout_ms == 0 → дефолт 200 мс.  
// false, если Core 1 ещё не дошёл до loop1().  
bool core_sync_park_core1(uint32_t timeout_ms);  
void core_sync_unpark_core1(void);  
  
bool core_sync_core0_parked(void);        // Core 0 внутри RAM-цикла  
bool core_sync_core0_park_pending(void);  // есть необслуженный запрос к Core 0  
bool core_sync_core1_ready(void);         // Core 1 дошёл до loop1()  
  
// Хук остановки/перезапуска работы Core 1 вокруг парковки.  
// В маяке — остановка MASH-дизера tonegen (если он крутится на Core 1).  
// Реализация — в vfo_dds.cpp; по умолчанию слабая заглушка.  
void core1_park_stop_hook(void);  
void core1_park_start_hook(void);  
  
struct core_sync_stats {  
    uint32_t park0_requests;  
    uint32_t park0_ack;  
    uint32_t park0_timeouts;  
    uint32_t park1_requests;  
    uint32_t park1_ack;  
    uint32_t park1_timeouts;  
    uint32_t park_releases;  
    uint32_t park_reentrant;  
    uint32_t park0_dead_initiator;   // Core 0 вышел из парковки по потолку  
    uint32_t park1_dead_initiator;   // Core 1 вышел из парковки по потолку  
};  
  
// Аппаратный спинлок для PLL-перестроек.  
// Неблокирующий захват: false = занято, контролируемый отказ.  
bool core_sync_pll_try_lock(void);  
void core_sync_pll_unlock(void);  
  
void core_sync_get_stats(core_sync_stats *out);  
