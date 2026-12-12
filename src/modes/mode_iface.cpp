// ============================================================================  
// mode_iface.cpp — реестр модов  
// ============================================================================  
  
#include "mode_iface.h"  
  
const Mode* mode_by_id(uint8_t id) {    
  switch (id) {
    case MODE_CW:   return mode_cw();
    case MODE_JTTY: return mode_jtty();
    case MODE_RTTY: return mode_rtty();
    case MODE_RSID: return mode_rsid();
    default:        return nullptr;
  }    
}    
