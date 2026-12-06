# BUGS.MD — журнал дефектов RP2040_Climate_Beacon  
  
## BUG-001: USB-диск не энумеруется (исправлено в 9ecda09)  
  
**Симптом:** heartbeat (WS2812) работает, Serial есть, диск у хоста не появляется.  
  
**Причина (две составляющие):**  
1. `TinyUSBDevice.task()` не вызывался ни в `loop()`, ни во время ожидания  
   Serial — стек TinyUSB не обслуживал запросы энумерации и MSC-команды.  
2. Регистрация MSC-дескрипторов (`usb_msc.begin()`) выполнялась в `fm_init()`  
   ПОСЛЕ `Serial.begin()` + 2-секундного ожидания — хост энумерировал  
   устройство без MSC-интерфейса.  
  
**Исправление:**  
- `fm_init()` разделён: `fm_msc_register()` (дескрипторы, `setUnitReady(false)`)  
  вызывается первой строкой `setup()`, до энумерации; `fm_init()` оставляет  
  загрузку образа и `fm_set_ready()`.  
- `TinyUSBDevice.task()` добавлен в `loop()` и в цикл ожидания Serial.  
- Эталон: RP2040_beaconV1 (`init_usb_msc_interface()` первым в setup,  
  `TinyUSBDevice.task()` в loop).  
  
**Файлы:** `RP2040_Climate_Beacon.cpp`, `src/storage/file_manager.cpp`,  
`src/storage/file_manager.h`  
  
**Проверка:** диск 128 КБ виден хостом, файлы читаются.  
  
---  
  
## Ранее исправлено (16e9e22)  
  
- `fm_dir_set_size`: static-объявление / extern-определение — ошибка компиляции.  
- `fm_init()` до `flash_store_init()` — чтение FOBJ_CONFIG по непросканированным слотам.  
- `rtc_poll()` при `s_wire == nullptr` — разыменование нулевого указателя.  
- `snprintf("%s", String)` — UB, добавлены `.c_str()`.  
- `hw_cfg` нулевой → `power_init()` дёргал GP0 (I2C SDA).  
- `rtc_dev_init()` до `board_init()` — пинг по неподнятой шине.  
- `s_tx_task == -1` при TXTEST → `scheduler_tasks()[-1]`.  
- `s_idle_enter_ms` не обновлялась — сон по uptime, а не по времени в IDLE.  
- Отсутствовали `setup1()`/`loop1()` — `core_sync_park_core1()` всегда false.  
- `CFG_TUD_MSC` в build_flags — дубль, ядро определяет само.  
  
---  
  
## Открытые дефекты  
  
### BUG-002: FOBJ_CONFIG не помещается в слот Flash  
Образ диска 128 КБ (`FM_DISK_SIZE`), слот `flash_store` — 4 КБ  
(`FS_DATA_MAX` = 4080). `flash_store_write(FOBJ_CONFIG, ram_disk, 131072)`  
всегда возвращает false → содержимое диска не переживает ребут.  
**Решение:** хранить файлы по отдельным типам объектов либо расширить  
геометрию слотов (32 × 4 КБ под образ).  
  
### BUG-003: ERROR_RECOVERY не гасит ВЧ  
`beacon_process_requests()` при ошибке во время TX снимает  
`is_transmitting` и идёт в `ST_ERROR_RECOVERY`, минуя `ST_TX_STOP` —  
AMP и несущая остаются включёнными.  
**Решение:** при `is_transmitting` переходить в `ST_TX_STOP`.  
  
### BUG-004: повторный сон завершается мгновенно  
`power_enter_sleep()`: статический `sleep_t0` не сбрасывается после  
пробуждения → `slept` уже > budget при следующем входе.  
**Решение:** обнулять `sleep_t0` после цикла сна.  
  
### BUG-005: конфликт владельцев Core 1  
`loop1()` крутит `core_sync_core1_poll()`, но `tonegen` запускает Core 1  
через `multicore_launch_core1(tg_core1_entry)` без полла парковки.  
При активном DDS-бэкенде Flash-операции будут таймаутить.  
**Решение:** полл парковки внутри `tg_core1_entry` либо запрет  
Flash-записей при активном tonegen.  
  
### Латентные (не проявляются сейчас)  
- `serial_cmd.cpp`: `extern Adafruit_USBD_MSC usb_msc` против `static`  
  в `file_manager.cpp` — ошибка линковки при первом использовании.  
- `rtc.h`: `rtc_init(TwoWire*)` объявлен, не определён.  
- `led.cpp`: жёсткий GP16 против `hw_cfg.pin_led = 25` — два источника истины.  
- `jtty_encode_message()` возвращает число кадров, документировано как тоны.  
- `board_run_dds_cal()` — заглушка, `proven` всегда 0.  
- `sensors.cpp`: `s_shared_with_rtc = true` захардкожено — отсечка питания  
  датчиков не работает.



