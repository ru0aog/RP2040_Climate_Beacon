#pragma once  
// ============================================================================  
// rsid.h — мода RSID: 16-тоновая MFSK-маркер перед посылкой  
// ============================================================================  
  
#include "mode_iface.h"  
  
// Коды RSID (по таблице fldigi)  
#define RSID_RTTY_45   39  
#define RSID_RTTY_50   37  
// #define RSID_JTTY   <код> — добавить при наличии в таблице  
  
const Mode* mode_rsid(void);  
  
// Загрузка кода RSID (до start()). false — код вне диапазона.  
bool rsid_load_code(uint8_t code);
