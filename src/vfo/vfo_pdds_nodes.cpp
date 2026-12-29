// ============================================================================
// src/vfo/vfo_pdds_nodes.cpp — сканер чистых целочисленных узлов PIO-DDS
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "vfo_pdds.h"  
#include "vfo_dds.h"              // calibrated_xosc_hz()  
#include "../watchdog.h"  
#include <Arduino.h>  
  
// Потолок pll_sys — дублируем локально, чтобы не тянуть приватный #define  
// из vfo_pdds.cpp. Держать синхронно с PDDS_CLK_SYS_MAX_HZ.  
#define PDDSNODES_CLK_MAX_HZ  390000000ULL  
  
// Сканирует pll-сетку и печатает все чистые узлы (frac=0, step=0)  
// в полосе [f_start_hz, f_end_hz]. Формат строки:  
//   [PDDSNODES] f=<Hz> int=<n> clk=<Hz>  
void vfo_pdds_scan_nodes(uint32_t f_start_hz, uint32_t f_end_hz) {  
    if (f_start_hz == 0 || f_end_hz <= f_start_hz) {  
        Serial.println("[PDDSNODES] usage: PDDSNODES <f_start_hz> <f_end_hz>");  
        return;  
    }  
  
    uint64_t xosc = calibrated_xosc_hz();  
  
    // Буфер уникальных узлов: по каждой f_out храним вариант с максимальным clk  
    // (больший clk при том же int_d — лучший запас по gate и меньший swing,  
    //  если вдруг придётся дизерить рядом с узлом).  
    struct Node { uint32_t f_hz; uint16_t int_d; uint32_t clk_hz; };  
    static Node nodes[512];  
    uint16_t n_nodes = 0;  
    bool overflow = false;  
  
    Serial.printf("[PDDSNODES] scan %lu..%lu Hz\n",  
                  (unsigned long)f_start_hz, (unsigned long)f_end_hz);  
  
    // Та же сетка, что в солвере: refdiv 1..3, postdiv1 1..7, postdiv2 1..7,  
    // fbdiv 16..320. Узел: f_out = clk/(2*int_d), int_d >= 2.  
    for (uint32_t refdiv = 1; refdiv <= 3 && !overflow; refdiv++) {  
        for (uint32_t postdiv1 = 1; postdiv1 <= 7 && !overflow; postdiv1++) {  
            for (uint32_t postdiv2 = 1; postdiv2 <= 7 && !overflow; postdiv2++) {  
                for (uint32_t fbdiv = 16; fbdiv <= 320; fbdiv++) {  
                    uint64_t vco = xosc * fbdiv / refdiv;  
                    if (vco < 750000000ULL || vco > 3800000000ULL) continue;  
                    uint64_t clk = vco / (postdiv1 * postdiv2);  
                    if (clk < 48000000ULL || clk > PDDSNODES_CLK_MAX_HZ) continue;  
  
                    // int_d, дающие f_out в полосе: int_d ~ clk/(2*f)  
                    uint64_t d_lo = clk / (2ULL * f_end_hz);  
                    uint64_t d_hi = clk / (2ULL * f_start_hz) + 1;  
                    if (d_lo < 2) d_lo = 2;  
                    if (d_hi > 0xFFFF) d_hi = 0xFFFF;  
  
                    for (uint64_t d = d_lo; d <= d_hi; d++) {  
                        uint64_t f_out = clk / (2ULL * d);  
                        if (f_out < f_start_hz || f_out > f_end_hz) continue;  
  
                        // Дедупликация: та же f_out — оставляем больший clk  
                        bool dup = false;  
                        for (uint16_t i = 0; i < n_nodes; i++) {  
                            if (nodes[i].f_hz == (uint32_t)f_out) {  
                                if (clk > nodes[i].clk_hz) {  
                                    nodes[i].clk_hz = (uint32_t)clk;  
                                    nodes[i].int_d  = (uint16_t)d;  
                                }  
                                dup = true;  
                                break;  
                            }  
                        }  
                        if (dup) continue;  
  
                        if (n_nodes >= 512) { overflow = true; break; }  
                        nodes[n_nodes].f_hz   = (uint32_t)f_out;  
                        nodes[n_nodes].int_d  = (uint16_t)d;  
                        nodes[n_nodes].clk_hz = (uint32_t)clk;  
                        n_nodes++;  
                    }  
                    if (overflow) break;  
                }  
                if (overflow) break;  
            }  
            if (overflow) break;  
        }  
        wd_report(WD_CH_MAIN_LOOP);  
    }  
  
    // Сортировка по возрастанию f_hz (insertion sort — узлов немного)  
    for (uint16_t i = 1; i < n_nodes; i++) {  
        Node key = nodes[i];  
        int16_t j = (int16_t)i - 1;  
        while (j >= 0 && nodes[j].f_hz > key.f_hz) {  
            nodes[j + 1] = nodes[j];  
            j--;  
        }  
        nodes[j + 1] = key;  
    }  
  
    for (uint16_t i = 0; i < n_nodes; i++) {  
        if (i == 0) {  
            Serial.printf("[PDDSNODES] f=%lu int=%u clk=%lu step=---\n",  
                          (unsigned long)nodes[i].f_hz,  
                          (unsigned)nodes[i].int_d,  
                          (unsigned long)nodes[i].clk_hz);  
        } else {  
            Serial.printf("[PDDSNODES] f=%lu int=%u clk=%lu step=%lu Hz\n",  
                          (unsigned long)nodes[i].f_hz,  
                          (unsigned)nodes[i].int_d,  
                          (unsigned long)nodes[i].clk_hz,  
                          (unsigned long)(nodes[i].f_hz - nodes[i-1].f_hz));  
        }  
    } 
    Serial.printf("[PDDSNODES] done: %u unique nodes%s\n",  
                  (unsigned)n_nodes, overflow ? " (truncated)" : "");  
}

