// ============================================================================  
// mode_iface.cpp — реестр модов  
// ============================================================================  
  
#include "mode_iface.h"  
  
const Mode* mode_by_id(uint8_t id) {  
  switch (id) {  
    case MODE_JTTY: return mode_jtty();  
    default:        return nullptr;  
  }  
}  
