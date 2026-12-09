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



## BUG-006: CARRIER при активной передаче → цикл TX_ABORT и ребут (исправлено)  
  
**Симптом:** `TXLOOP 145271000` → `CARRIER 0 145833333` без `TXSTOP` →  
серия `TX_ABORT` и перезагрузка.  
  
**Причина:** `si5351_carrier()` стирал кэш сетки (`s_grid_n=0`,  
`s_grid_pll=false`) и перестраивал PLLA, а JTTY-автомат продолжал слать  
тоны через `set_freq` со старыми частотами → каждый вызов падал  
(`a<8` в `si_calc_ms`) → `TX_ABORT` по кругу → watchdog.  
  
**Исправление:** guards `rt.state == ST_TX_ACTIVE` в трёх точках  
драйвера: `si5351_carrier` (`[CARR] FAIL: TX active`),  
`si5351_prepare_grid` (`[GRID] FAIL: TX active`), `si5351_set_freq_mHz`  
(промах кэша при активном TX → отказ). В CLI — проверка с подсказкой  
«сначала TXSTOP».  
  
**Файлы:** `src/vfo/si5351_driver.cpp`, `src/serial_cmd.cpp`  
  
**Проверка:** `TXLOOP` → `CARRIER` → отказ без ребута; `TXSTOP` →  
`CARRIER` работает.  
  
---  
  
## BUG-007: I и N перепутаны в таблице ITA-2 (исправлено)  
  
**Симптом:** fldigi декодирует `TESTNIG CLNMATE` вместо  
`TESTING CLIMATE`.  
  
**Причина:** в `ita2_ltrs[26]` коды I и N переставлены. По референсу  
`RP2040_audio_dsp/src/modes/rtty_tx.cpp` (`baudot_ltrs`): код 6 = `I`,  
код 12 = `N`. Ошибка маскировалась: I=6 и N=12 — бит-реверсивная пара,  
похоже на неверный порядок бит, но остальной текст декодировался верно.  
  
**Исправление:** `ita2_ltrs['I'-'A']=6`, `ita2_ltrs['N'-'A']=12`.  
Заодно исправлена FIGS-таблица: код 6 = `'8'`, код 12 = `','`  
(были переставлены).  
  
**Файлы:** `src/modes/rtty.cpp`  
  
**Проверка:** `RTTYTX 14097000 TESTING CLIMATE 8,8` → fldigi RTTY-45  
показывает текст без подмен.  
  
---  
  
## BUG-008: таблица МТК-2 в формате Unicode вместо wire-формата (исправлено)  
  
**Симптом:** кириллица в RTTYTX молча пропускалась — ни один символ  
не кодировался.  
  
**Причина:** `mtk2_rus[]` заполнена кодпоинтами Unicode (`0x0415`),  
а сравнение в `rtty_encode` идёт с wire-форматом `(c2<<8)|c`  
(`0x95D0` для Д0 95). Совпадений нет → `continue`.  
  
**Исправление:** таблица переписана в формате референса  
(`0x95D0` = Е, `0x90D0` = А и т.д.); убраны записи `\n`/пробел/`\r`  
в МТК-2 — в референсе их нет, пробел идёт через ASCII-ветку  
со сбросом в LTRS.  
  
**Файлы:** `src/modes/rtty.cpp`  
  
**Проверка:** `RTTYTX 14097000 ПРИВЕТ RU0AOG` → кириллица декодируется  
в русском регистре fldigi.  
  
---  
  
## BUG-009: g_rsid_code объявлен extern, но не определён (исправлено в 4d023d1)  
  
**Симптом:** ошибка линковки; `RSIDTX <freq> <код>` игнорировал код —  
всегда передавался 39.  
  
**Причина:** `serial_cmd.cpp` писал `extern uint8_t g_rsid_code`,  
определения не было; `st_tx_prepare` брал код только из `t->param`.  
  
**Исправление:** `g_rsid_code = 39` определён в главном файле,  
`MODE_RSID` ветка: `t->active ? t->param : g_rsid_code`; сброс в 39  
в `st_tx_stop`. Плюс недостающие include `mode_iface.h`/`rtty.h`/`rsid.h`  
в трёх файлах.  
  
**Файлы:** `RP2040_Climate_Beacon.cpp`, `src/serial_cmd.cpp`,  
`src/storage/config_parser.cpp`  
  
---  
  
## BUG-010: близкие спуры дробного MS в полосе приёмника (исправлено)  
  
**Симптом:** `TXLOOP 50000000` — сетка принята со спурами 443–1318 Гц  
от несущей (`NOQUAL`), внутри полосы приёмника JTTY.  
  
**Причина:** скоринг `tune_pll` «минимальный q» выбирал дроби вида  
`1/37928` — спур слабый, но в 443 Гц от несущей. Метрика `f/q²`  
(первая версия) усугубляла: при фиксированной f тянула q вверх,  
сдвигая спур к несущей.  
  
**Исправление (два уровня):**  
1. `si_best_frac`: перебор полуконвергентов, максимум q при жёстком  
   условии `f/q ≥ SI_SPUR_MIN_HZ` (8 кГц); fallback — прежняя логика.  
2. `tune_pll`: скоринг кандидатов VCO по `(min_q, min_offset)` только  
   по дробным MS (целые исключены); если ни один кандидат не прошёл  
   порог — резервный прежний скоринг (сетка не отказывает).  
3. `prepare_grid`: если принятый кандидат `NOQUAL` с `min_off < 2 кГц` —  
   fallback в `si5351_prepare_grid_pll` (integer-MS).  
  
**Файлы:** `src/vfo/si5351_driver.cpp`  
  
**Проверка:** `TXLOOP 50000000` → `min_off=443 Hz < 2 kHz — пробуем  
integer-MS` → `d=12`, чистый тон (подтверждено на слух).  
`TXLOOP 109000000` → `min_off=27270` — классический путь без изменений.  
  
---  
  
## Тесты Si5351 (регрессионный набор)  
  
Все команды — через USB CDC, между командами `TXSTOP`.  
Контроль: лог `[PLL]`/`[MS]`/`[GRID]` + слух/водопад на приёмнике.  
  
### Режим 1: integer-MS + PLLA per tone (≤30 МГц)  
  
| Команда | Ожидаемое |  
|---|---|  
| `TXLOOP 136000` | `d=4400 (R) rdiv=3`, PLLA a=23, err ≤2 мГц — ветка R-divider |  
| `TXLOOP 1838000` | `d=326`, err ≤30 мГц |  
| `TXLOOP 7074000` | `d=84`, эталонный КВ-бэнд |  
| `TXLOOP 14097000` | `d=44`, err 37–215 мГц |  
| `TXLOOP 28097000` | `d=20`, верхняя граница режима |  
| `TXLOOP 29990000` | `d=20`, вплотную к порогу 30 МГц |  
  
Везде: `[PLL-T] grid: n=4 ... — переключение через PLLA`,  
`LOCKED after 1 polls`, `TX_START` без `TX_ABORT`.  
  
### Режим 2: статичный PLL + дробный MS a≥8 (30–110 МГц)  
  
| Команда | Ожидаемое |  
|---|---|  
| `TXLOOP 30010000` | классический путь, `min_off ≥ 8 кГц` или NOQUAL-лог |  
| `TXLOOP 50000000` | NOQUAL `min_off=443` → fallback integer-MS `d=12` |  
| `TXLOOP 109000000` | `a=8`, `min_q=109 min_off=27270`, эталон |  
| `TXLOOP 109999000` | верхняя граница классического режима |  
  
В логе `[PLL]`: `anchor=`, `min_q=`, `min_off=`, `pll_spur~`.  
В `[MS]`: дроби `p/q` с `spur~` ≥ 8 кГц при err в допуске.  
  
### Режим 3: PLL-per-tone d=6 (110–146.6 МГц)  
  
| Команда | Ожидаемое |  
|---|---|  
| `TXLOOP 110001000` | pass1 FAIL (a≥8 невозможен) → `d=6`, PLLA a=26 |  
| `TXLOOP 125271000` | `d=6`, a=30 |  
| `TXLOOP 145271000` | `d=6`, a=34, err ≤1.9 Гц при шаге 31.25 Гц |  
  
Везде: `[PLL-T] tone0..3 d=6 PLLA a=.. b=..`, `LOCKED after 1 polls`.  
  
### Границы и отказы  
  
| Команда | Ожидаемое |  
|---|---|  
| `TXLOOP 146700000` | отказ CLI: «вне 8 кГц..146 МГц» |  
| `CARRIER 0 145833333` | целый a=6, `MSx_INT`, `pll_int`, LOCKED |  
| `CARRIER 0 148000000` | FAIL: мёртвая зона 146.7–150 МГц, диагностика VCO |  
| `CARRIER 0 145833333` при активном TXLOOP | `[CARR] FAIL: TX active` — без TX_ABORT-цикла |  
| `TXLOOP` при активном TX | `автомат занят` |  
  
### RTTY/RSID (моды поверх сетки)  
  
| Команда | Ожидаемое |  
|---|---|  
| `RTTYTX 14097000 TESTING CLIMATE 8,8` | tones=2, step=170000 мГц, base=freq−85 Гц; fldigi RTTY-45 декодирует без подмен |  
| `RTTYTX 14097000 INV TEST` | инверсия mark/space |  
| `RTTYTX 14097000 ПРИВЕТ RU0AOG` | МТК-2: кириллица в русском регистре |  
| `RTTYLOOP 14097000 TEST RU0AOG` | кольцо до `TXSTOP` |  
| `RSIDTX 14097000 39` | tones=16, ~0.7 с; fldigi захватывает маркер RTTY-45 |  
| `TXSTOP` во время любой передачи | `TX_ABORT arg=5` → IDLE |  
  
### Что считать регрессией  
  
- `TX_ABORT` без команды `TXSTOP` (кроме честного VFO_ERROR).  
- `spur~` < 8 кГц в `[MS]` при принятой (не NOQUAL-fallback) сетке.  
- `LOCKED` после >3 polls или `lol_a=1` в статусе после захвата.  
- Подмены букв/цифр в декоде fldigi (таблицы ITA-2/МТК-2).  
- Ребут после любой команды при активной передаче.


---  
  
## BUG-011: циклический ребут ~5 с, нет ни порта, ни диска (исправлено)  
  
**Симптом:** после перехода на FAT16 плата уходит в цикл перезагрузок,  
USB не энумеруется вообще.  
  
**Причина (три составляющие):**  
1. `fm_msc_register()` вызывался дважды — из `setup()` и из `fm_init()`  
   (добавлен туда при правках) → повторный `usb_msc.begin()` ронял  
   TinyUSB-стек до энумерации.  
2. `fm_init()` → `fm_write_defaults()` → `fm_log_append()` →  
   `flash_log_append()` → `core_sync_park_core1()` — flash-операция  
   в boot-пути до готовности core1/парковки → зависание/падение.  
3. Watchdog, armed в прошлой сессии, переживает soft-reset — цикл  
   самоподдерживался до холодной заливки через BOOTSEL.  
  
**Исправление:**  
- `fm_msc_register()` — только в `setup()`, до `Serial.begin()`  
  (которая вызывает `TinyUSBDevice.begin()`); из `fm_init()` убран.  
- Первичная заливка дефолтов/заголовка лога — лениво из `fm_update()`  
  в `loop()`, когда core1 уже крутит `core_sync_core1_poll()`.  
- `flash_log_append()` отказывает при `millis() < 5000` — boot-гард.  
  
**Урок:** любой вызов, ведущий к flash erase/program, нельзя делать  
из `setup()`/boot-пути — только из `loop()` после `core_sync_init()`  
и старта core1. Watchdog переживает soft-reset: при отладке циклических  
ребутов заливать только через BOOTSEL.  
  
**Файлы:** `RP2040_Climate_Beacon.cpp`, `src/storage/file_manager.cpp`,  
`src/storage/flash_store.cpp`  
  
---  
  
## BUG-012: плата «зависала» через 5 с — уходила в SLEEP при воткнутом USB (исправлено)  
  
**Симптом:** `STATE_CHANGE arg=41` (IDLE→SLEEP) через ~5 с после boot,  
COM-порт отваливался, выглядело как зависание.  
  
**Причина:** `rt.usb_connected` никто не выставлял — колбэки  
`tud_mount_cb`/`tud_umount_cb` отсутствовали, а запись в msc-колбэках  
была утеряна при переписывании file_manager. `power_sleep_allowed()`  
считал кабель выдернутым → `power_enter_sleep()` крутил `__wfi()`,  
USB-стек не обслуживался.  
  
**Исправление:** добавлены `tud_mount_cb`/`tud_umount_cb`/  
`tud_suspend_cb`/`tud_resume_cb`, выставляющие `rt.usb_connected`.  
  
**Урок:** флаг «USB подключён» должен ставиться по событию монтирования  
TinyUSB, а не по трафику — до первой записи хоста плата уже может уснуть.  
  
**Файлы:** `RP2040_Climate_Beacon.cpp`  
  
---  
  
## BUG-013: ложный сброс watchdog через 120 с после boot (исправлено)  
  
**Симптом:** `[WD] Канал 1 завис (120001 мс > 120000 мс) — сброс`  
через ~2 мин работы, без реального зависания.  
  
**Причина:** `WD_CH_STATE` стартовал не-suspended, а `beacon_set_state`  
кормил канал только на переходах в рабочие состояния. Автомат сидел  
в IDLE (suspended-ветка), но если стартовое состояние не попадало  
в список suspend — канал голодал 120 с.  
  
**Исправление:** `s_ch[WD_CH_STATE].suspended = true` в `wd_init()`  
(автомат уже в IDLE); в `beacon_set_state` при переходе в рабочее  
состояние — `wd_resume()` вместо `wd_report()` (снимает suspend и  
кормит одним вызовом).  
  
**Урок:** канал watchdog, кормящийся только на переходах, обязан  
стартовать suspended — иначе первый же длинный простой = ложный сброс.  
  
**Файлы:** `src/watchdog.cpp`, `src/beacon_state.cpp`  
  
---  
  
## BUG-014: серия ошибок сборки при переходе FAT12→FAT16 (исправлено)  
  
**Симптом:** каскад ошибок: `FM_COUNT was not declared`,  
`too many initializers`, `no member named 'lba'/'name83'`,  
`undefined reference to fm_file_size/fm_update/fm_msc_register/  
config_parse_set`, `control reaches end of non-void function`,  
`a function-definition is not allowed here`.  
  
**Причина (по видам):**  
1. **Рассинхрон хедера и cpp:** `file_manager.h` остался FAT12  
   (`FM_FILE_COUNT`, `FmFile` без `lba`/`name83`, `FM_SECTOR_COUNT=256`),  
   cpp переписан под FAT16. Плюс `FM_FAT_SECTORS=40` в хедере против  
   80 в cpp — FAT вдвое меньше нужного (10240 записей < 20438 кластеров).  
2. **Потерянные определения:** при переписывании выпали `fm_file_size`,  
   `fm_update`, `fm_msc_register`, `pc_file_written`,  
   `pc_written_regions`, `last_msc_write_time`, `fm_file_table`.  
3. **Сигнатуры:** `config_parse_set`/`fm_default_set_txt()` не  
   существуют — реальные `cfg_parse_set(buf,len,&hw_cfg)` и  
   `fm_default_set_txt(buf,&len)`.  
4. **Скобки:** в `msc_read_cb` нехватка `}` в ветке README →  
   `return`/`memset` оказались внутри `for`, функция «не закрыта»,  
   всё ниже парсилось как вложенное (5 ошибок-следствий).  
5. **Дубли макросов:** `FS_LOG_MAGIC` определён в хедере и cpp  
   с разными значениями; `FS_SECTOR_SIZE`/`FS_SLOTS`/`FM_SECTOR_*`  
   дублировались в cpp после переноса в хедер.  
6. `memcpy(&b[43], "CLIMATE  ", 11)` — литерал 10 байт, читается 11  
   (`-Wstringop-overread`); метка тома = ровно 11 байт без `\0`.  
  
**Исправление:** хедер приведён к FAT16 (геометрия 80/1/82,  
`FM_COUNT`, `FmFile{name83,first_cluster,clusters,lba,max_size,  
read_only}`), восстановлены определения, сигнатуры выровнены с  
`config_parser.cpp`, скобки исправлены, дубли макросов удалены.  
  
**Урок:** при смене формата/геометрии сначала править хедер  
(единый источник констант и структур), потом cpp; `grep` по всем  
именам из хедера после правки. Ошибка «function-definition is not  
allowed here» почти всегда = незакрытая `}` выше по файлу.  
  
**Файлы:** `src/storage/file_manager.h`, `src/storage/file_manager.cpp`,  
`src/serial_cmd.cpp`, `src/storage/flash_store.cpp`  
  
---  
  
## BUG-015: LOG.TXT обрезан до 4 КБ / SHEM.GIF больше резерва (исправлено)  
  
**Симптом:** лог во flash-окне 512 КБ, но хост видел только первые  
4 КБ; реальный GIF ~103 КБ при `max_size=40960` — файл обрезался.  
  
**Причина:** файловая таблица FAT12 давала LOG.TXT 8 кластеров (4 КБ)  
и SHEM.GIF 40 КБ — окна не соответствовали реальным данным.  
  
**Исправление:** переход на FAT16 10 МБ (по образцу `af_fm.cpp`  
RP2040_audio_dsp): FAT синтезируется формулой, файлам выделены  
фиксированные окна кластеров (SET/TX 8 КБ, README 24 КБ, SHEM 128 КБ,  
DEVICES 2 КБ, LOG 512 КБ). `msc_read_cb` для LOG читает из XIP-окна  
по `flash_store_log_len()`, хвост нулями; запись в read-only файлы  
проглатывается с OK.  
  
**Урок:** `max_size` в таблице файлов — жёсткий потолок видимого  
хостом размера; при росте данных сначала расширять окно кластеров,  
потом данные. `static_assert(shem_gif_len <= резерв)` — защита  
от переполнения при следующей замене ресурса.  
  
**Файлы:** `src/storage/file_manager.cpp`, `src/storage/file_manager.h`,  
`src/storage/shem_gif.h`, `tools/bin2h.py`  
  
---  
  
## BUG-016: лог перезаписывался целиком через RAM-буфер 64 КБ (исправлено)  
  
**Симптом:** `climate_flush` читал весь LOG.TXT в `log_buf[64K]`,  
дописывал и перезаписывал файл — рост лога упирался в буфер,  
запись шла через FOBJ_LOG-слот (4 КБ — не влезал).  
  
**Причина:** архитектура «файл в RAM-диске + зеркало во flash»  
не масштабировалась на сотни КБ лога.  
  
**Исправление:** лог переведён в append-only flash-окно 512 КБ  
(`FS_LOG_FLASH_OFF`): `flash_log_append()` дописывает страницами  
с сохранением начала страницы, wrap → `flash_log_clear()`; длина  
восстанавливается сканом окна в `flash_store_init()` (секторная  
гранулярность + подрезка 0xFF-хвоста). `FOBJ_LOG`/`FREQ_LOG` удалены,  
`fm_log_append()` — единственная точка записи, обновляет размер  
в каталоге.  
  
**Урок:** данные, которые только растут, — в append-окно flash,  
а не в RAM-файл с полным перезаписыванием. Заголовок окна (magic)  
пишется один раз — повторная программа страницы 0 невозможна  
(биты 0→1) и затёрла бы данные.  
  
**Файлы:** `src/storage/flash_store.cpp`, `src/storage/flash_store.h`,  
`src/storage/file_manager.cpp`, `src/climate.cpp`  


