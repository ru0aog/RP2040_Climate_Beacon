// ============================================================================
// src/modes/mode_iface.cpp — реестр кодеков видов связи и общий буфер scratch
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "mode_iface.h"  
#include "../trx/tx_seq.h"       // mode_seq — секвенсор сегментов

alignas(4) uint8_t g_mode_scratch[MODE_SCRATCH_BYTES];

const Mode* mode_by_id(uint8_t id) {    
  switch (id) {
    case MODE_CW:   return mode_cw();
    case MODE_JTTY: return mode_jtty();
    case MODE_RTTY: return mode_rtty();
    case MODE_RSID: return mode_rsid();
    case MODE_SEQ:  return mode_seq();
    case MODE_HELL: return mode_hell();
    case MODE_WHELL: return mode_whell();
    case MODE_AX25: return mode_ax25();
    case MODE_OLIVIA:   return mode_olivia();
    case MODE_CONTESTIA:return mode_contestia();
    case MODE_MFSK16:   return mode_mfsk16();
    case MODE_THOR:     return mode_thor();
    case MODE_NAVTEX:   return mode_navtex();
    case MODE_DOMINOEX: return mode_dominoex();
    case MODE_FSQ:      return mode_fsq();
    case MODE_IFKP:     return mode_ifkp();
    case MODE_WSPR:     return mode_wspr();
    case MODE_QRSS:     return mode_qrss();
    case MODE_FT8:      return mode_ft8();
    case MODE_PSK31:    return mode_psk31();
    case MODE_SSTV:     return mode_sstv();
    default:        return nullptr;
  }    
}
