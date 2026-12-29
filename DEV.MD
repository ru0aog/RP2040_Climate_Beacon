# DEV.MD — RP2040_Climate_Beacon: архитектура и устройство кода  
  
## Планировщик (src/scheduler.cpp)    
    
- Два режима интервалов: `interval_min` — сетка от СТАРТ (ленивый маяк),    
  `interval_sec` (Sxx в TX.TXT) — пауза от конца предыдущей TX (активный маяк).    
