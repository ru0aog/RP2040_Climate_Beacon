#pragma once
// ============================================================================
// src/vfo/vfo_dds.h — DDS-тонгенератор на PLL_USB + CLOCK_GPOUT (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Спецификация:
//  - Постоянная тактовая топология (вход в setup() до старта USB): pll_sys
//    разгоняется до 192 МГц и питает системные домены (USB, ADC, RTC),
//    clk_peri переводится на XOSC 12 МГц, а pll_usb полностью освобождается
//    под ВЧ-синтез через делитель 24.8 блока clk_gpout (GP21/23/24/25);
//  - Поддержка калибровки частоты кварцевого резонатора в ppb;
//  - Гибридный поиск раскладки PLL (притяжка к чистому целочисленному узлу
//    для однотонового режима либо минимаксная оптимизация шага дизера по
//    всей многотоновой сетке с кэшированием расчётов);
//  - Фазово-непрерывная манипуляция тонами и 32-битный MASH-дизер на Core 1.
//
// Зависимости (для экспорта в сторонние проекты):
//   - Файлы: src/vfo/vfo_iface.h, src/led.h, src/trx/core_sync.h,
//            src/storage/config_parser.h, src/watchdog.h
//            (<hardware/clocks.h>, <hardware/pll.h>, <hardware/vreg.h>)
//   - Аппаратура/шины: PLL_SYS, PLL_USB, регулятор напряжения и выходы GPOUT0..3
//
// Порядок использования (API):
//   1. vfo_dds_pin_valid() / vfo_dds_enter() — проверка пина и перестройка
//      клоковых доменов в setup() до инициализации TinyUSB;
//   2. vfo_dds_find_nearest() / vfo_dds_tune_raw() — расчёт и загрузка
//      раскладки PLL и делителя под целевую частоту или сетку тонов;
//   3. vfo_dds_key() — включение и безопасное отключение выхода несущей;
//   4. vfo_dds_poll() — непрерывное обслуживание дизера в loop1() Core 1;
//   5. vfo_dds_release() / vfo_dds_exit() — остановка генерации после передачи.
// ============================================================================

#pragma once  
#include <stdint.h>  
#include <stdbool.h>  
#include <Arduino.h>  

// Калиброванная частота XOSC, Гц. Пока калибровка отключена — возвращает  
// номинал 12 МГц. Единая точка: когда калибровку вернёте, правится только  
// тело функции в vfo_dds.cpp, все вызовы остаются как есть.  
double calibrated_xosc_hz(void);  

/* ------------------------- Лимиты частотного плана ------------------------ */  
#define DDS_FREQ_MIN_HZ      499UL         // нижний край — делитель 24.8 до 2^24  
#define DDS_FREQ_MAX_HZ  256000000UL       // потолок GPOUT-DDS до 256 МГц  
  
#define DDS_VCO_MIN_HZ   400000000ULL  
#define DDS_VCO_MAX_HZ  3500000000ULL      // запас от измеренных 3.84 ГГц  
#define DDS_PLL_OUT_MAX  750000000ULL      // потолок входа делителя GPOUT  
  
#define DDS_CLEAN_ERR_HZ        10         // чистый узел при |err| <= 10 Гц  
  
/* Профиль разгона на время передачи */  
#define DDS_SYS_HZ      192000000ULL  
#define DDS_SYS_FBDIV    96u  
#define DDS_SYS_P1        6u  
#define DDS_SYS_P2        1u  
#define DDS_SYS_VSEL    VREG_VOLTAGE_1_15 
#define DDS_SYS_NOM_HZ   133000000ULL      // возврат при выходе  

/* ------------------------------ Конфигурация PLL -------------------------- */  
/* Раскладка pll_usb + делителя GPOUT (совместима с GpPllConfig) */  
struct DdsPllConfig {    
    uint32_t refdiv;        // 1..63    
    uint32_t fbdiv;         // 16..320    
    uint32_t p1;            // 1..7 (требуется p1 >= p2 — assert SDK)    
    uint32_t p2;            // 1..7    
    uint32_t gpout_div_q8;  // делитель GPOUT 24.8; 256 = 1.0      
    uint32_t dither_step;   // шаг MASH-1-1, 32 бит (0..2^32-1); 0 = без дизера      
};     
  
struct DdsPlan {  
    DdsPllConfig pll;  
    uint32_t f_act_hz;      // фактическая частота, Гц  
    int32_t  err_hz;        // f_act - f_target, Гц  
    bool     clean;         // gpout_div_q8 % 256 == 0  
    bool     valid;  
};  
  
/* --------------------------------- API ------------------------------------ */  
  
/* Вход в режим передачи: pll_sys->384 МГц (vsel=1.30 В, BAUDR-fix),  
   домены usb/adc/rtc/peri -> pll_sys, pll_usb свободен.  
   Вызывать один раз перед первым DDSRAW/DDSGRID.  
   Возвращает false при срыве LOCK. */  
bool     vfo_dds_enter(void);  
  
/* Сухой поиск ближайшей раскладки pll_usb+GPOUT (гибрид: чистый узел  
   при err<=DDS_CLEAN_ERR_HZ, иначе лучший дробный). ВЧ не включается. */  
DdsPlan  vfo_dds_find_nearest(uint32_t freq_hz);  
  
/* Применить готовую раскладку: pll_usb + clk_gpout на pin (GP21/23/24/25). */  
bool     vfo_dds_tune_raw(uint8_t pin, const DdsPllConfig* pll);  
  
/* Ключевание: enable/disable clk_gpout (пин остаётся на функции GPOUT). */  
void     vfo_dds_key(bool on);  
  
/* Полный выход: gpout off, домены -> pll_usb 48 МГц,  
   pll_sys -> 133 МГц, vsel -> дефолт. Идемпотентен. */  
void     vfo_dds_exit(void);  
  
/* Одна итерация дизера — вызывать из loop1() на Core 1 каждый цикл. */  
void     vfo_dds_poll(void);  

void vfo_dds_release(void);   // gpout off + running=false, разгон сохраняется

// Узкополосный режим (MFSK/RTTY): сохраняет точный MASH-шаг на ВЧ.
void vfo_dds_set_narrowband(bool on);

// Флаг телеграфного режима CW (true = разрешён clean-snap к статическим узлам)
extern volatile bool dds_cw_mode;

/* Диагностика */      
double   vfo_dds_carrier_hz(void);        
bool     vfo_dds_running(void);      
bool     vfo_dds_inited(void);    
    
void vfo_dds_init_lite(void);    
  
/* Пин способен выводить clk_gpout (GP21/23/24/25)?    
   Используется при выборе DDS-топологии в setup() и валидации    
   PIN_FREQ_OUT: true -> GPOUT-DDS, false -> PIO-DDS. */    
bool     vfo_dds_pin_valid(uint8_t pin);
