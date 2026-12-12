# DEV.MD — RP2040_Climate_Beacon: архитектура, устройство кода, ТЗ  

Документ описывает, как устроен проект и как воспроизвести каждый пункт  
ТЗ при разработке аналогичного устройства на RP2040. Эталон USB-части:  
RP2040_audio_dsp (src/af_usb.cpp, src/af_fm.cpp).
  
## Статус выполнения ТЗ  
  
| # | Пункт ТЗ | Статус | Реализация |  
|---|---|---|---|  
| 1.1 | Температура/влажность/давление | ✅ | `sensors.cpp`: AHT20 + BMP280/BME280, автоскан адресов, `sensors_measure()` |  
| 1.2 | Статистика min/max/avg | ⚠️ частично | `climate.cpp`: min/max/avg только по температуре; для P и H — только текущие значения |  
| 1.3 | Журнал измерений | ✅ | `LOG.TXT` → append-окно flash 512 КБ, `fm_log_append()`, заголовок при пустом логе |  
| 2.1 | JTTY (4-FSK) | ✅ | `modes/jtty.cpp`, `jtty_codec.cpp`, тоны через VFO-бэкенды |  
| 2.2 | Передача по расписанию | ✅ | `scheduler.cpp` + DS3231, слоты/дни недели из `SET.TXT` |  
| 2.3 | Русский регистр TEXT5 | ✅ | `jtty_codec.cpp`, кодировка LTRS/FIGS + кириллица |  
| 2.4 | Метеоданные в посылке | ✅ | `climate.cpp` → шаблоны `TX.TXT` |  
| 3.1 | PIO-DDS | ✅ | `vfo/tonegen.cpp`, PIO-программа, дизер `tg_poll()` на core1 |  
| 3.2 | Si5351 | ✅ | `vfo/vfo.cpp`, Wire1 |  
| 3.3 | Автовыбор + резервирование | ✅ | `vfo_iface.cpp`: probe → fallback, обрыв посылки при отказе |  
| 4.1 | RTC DS3231 | ✅ | `rtc.cpp`, `rtc_valid`, команда `SETTIME` |  
| 4.2 | Расписание: дни/интервалы | ✅ | `scheduler.cpp`, парсинг из `SET.TXT` |  
| 4.3 | Контроль достоверности времени | ✅ | `rtc_valid` флаг, проверка диапазона даты |  
| 4.4 | Питание периферии/энергосбережение | ✅ | `power.cpp`, отсечки питания датчиков/VFO; сон временно отключён |  
| 5.1 | Конфигурация файлами на USB-диске | ✅ | `file_manager.cpp`: виртуальный FAT16 10 МБ, `SET.TXT`/`TX.TXT`/`DEVICES.TBL` |  
| 5.2 | Энергонезависимое хранение | ✅ | `flash_store.cpp`: слоты + CRC32 + seq + valid-last; `fm_load_files()` восстанавливает при boot |  
| 5.3 | Защита от повреждения при отключении | ✅ | valid-флаг пишется последним; прерванная запись отбрасывается при скане слотов |  

  
## 0. Карта проекта  
  
    RP2040_Climate_Beacon.cpp   setup()/loop(), конечный автомат ST_*  
    src/config.h                дефолты пинов/частот (DEF_*)  
    src/beacon_state.*          rt, состояния, config_pending, запросы  
    src/sensors.cpp             AHT20/BMP280/BME280, шина, питание датчиков  
    src/climate.cpp             статистика, формирование телеметрии  
    src/rtc.cpp                 DS3231, rtc_valid  
    src/scheduler.cpp           расписание передач  
    src/power.cpp               отсечки питания, сон  
    src/board_init.cpp          скан периферии, DEVICES.TBL  
    src/modes/jtty*.cpp         JTTY 4-FSK, TEXT5  
    src/modes/rtty.cpp, rsid.cpp  
    src/vfo/*                   vfo_iface (выбор бэкенда), vfo (Si5351),  
                                tonegen (PIO-DDS на core1)  
    src/storage/file_manager.*  виртуальный FAT16-диск + TinyUSB MSC  
    src/storage/flash_store.*   транзакционное хранилище + лог-окно  
    src/storage/config_parser.* парсинг SET.TXT/TX.TXT → hw_cfg/tx_cfg  
    src/trx/core_sync.*         парковка core1 для flash-операций  
    src/serial_cmd.cpp          консольные команды  

## 1. Архитектура  
  
Два ядра RP2040:  
  
- **core0** — `loop()`: конечный автомат `rt.state` (IDLE → MEASURE → LOG_FLUSH →  
  CONFIG_UPDATE → TX_PREPARE → TX_ACTIVE → TX_STOP), USB-стек, парсер команд,  
  климат, расписание.  
- **core1** — `loop1()`: `core_sync_core1_poll()` (парковка для flash-операций —  
  XIP нельзя читать во время erase/program) + `tg_poll()` (DDS-дизер).  
  
Все flash-записи идут только через `core_sync_park_core1()` — core1  
останавливается в RAM, затем erase/program, затем unpark.  
  
## 2. USB-стек: CDC + MSC (критичный раздел)  
  
Ядро earlephilhower/arduino-pico, Adafruit TinyUSB.  
  
### Порядок в setup() — строго  
  
    core_sync_init();      // 1. парковка core1 — ДО flash-операций  
    flash_store_init();    // 2. скан слотов flash  
    fm_init();             // 3. построение образа диска + восстановление файлов  
    fm_msc_register();     // 4. MSC-дескрипторы + setUnitReady(true) + begin()  
    Serial.begin(115200);  // 5. энумерация (внутри — TinyUSBDevice.begin())  
  
### Правила (каждое выведено из реального бага)  
  
- НИКОГДА не вызывать TinyUSBDevice.begin() вручную до Serial.begin():  
  CDC-интерфейс регистрируется внутри Serial.begin(); при раннем старте  
  стека CDC не попадает в дескрипторы → нет ни COM-порта, ни диска.  
- Образ диска (boot/dir/файлы) строится ДО энумерации → fm_init() раньше  
  fm_msc_register().  
- setUnitReady(true) — ДО usb_msc.begin(): диск появляется одним  
  событием с COM-портом. Отложенный ready = диск «вставляется» отдельно.  
- setUnitReady(), вызванный до usb_msc.begin() из чужой функции  
  (fm_set_ready в fm_init), теряется — ready ставить только в регистрации.  
- platformio.ini: board_build.usb_stack = tinyusb, -D USE_TINYUSB.  
  
## 3. Виртуальный FAT16-диск (file_manager.cpp)  
  
Геометрия: 512-байтные сектора, кластер = 1 сектор, 1 FAT, root dir =  
1 сектор (16 записей — минимум для FAT16). В RAM только boot+dir+SET+TX+  
DEVICES (~19 КБ); FAT синтезируется формулой в msc_read_cb, README/SHEM —  
из rodata, LOG — окно flash через XIP.  
  
    LBA 0        boot (BPB FAT16, Volume ID = s_vid)  
    LBA 1..80    FAT (синтез: цепочки файлов + свободный пул)  
    LBA 81       root dir (6 файлов)  
    LBA 82+      SET.TXT, TX.TXT, README.TXT, SHEM.GIF, DEVICES.TBL,  
                 LOG.TXT, далее свободный пул (записи проглатываются)  
  
### Запись хоста (msc_write_cb)  
  
- boot/FAT — проглатывать с OK (отказ → ретраи и remount).  
- Каталог — memcpy, затем:  
  a) чужие записи (не из s_files) → 0xE5, включая LFN-сироты перед ними  
     (attr 0x0F, идущие подряд — иначе chkdsk «повреждённый длинный  
     элемент»);  
  b) для наших файлов: first_cluster (байты 26–27) — всегда авторитетный;  
     size (28–31): для редактируемых хостом файлов (SET/TX) — принять  
     хостовый, обрезав по резерву кластеров; для синтезируемых  
     (README/SHEM/LOG/DEVICES) — восстановить авторитетный.  
     Иначе хост портит метаданные → chkdsk «Неправильный размер».  
- Data-область SET/TX/DEVICES — писать в RAM-буфер, выставить  
  pc_file_written + last_msc_write_time (дебаунс 1 с в fm_update).  
  
### Дебаунс и применение (fm_update из loop())  
  
    покой 1 с → cfg_parse_set/tx → flash_store_request(FREQ_CONFIG)  
              → rt.config_pending = true  
  
НЕ beacon_set_state() напрямую — st_idle() сам переведёт в  
ST_CONFIG_UPDATE, когда нет TX. Прямой set_state вырывает посылку.  
  
### Пере-энумерация при смене размера  
  
Размер LOG.TXT растёт при append → хост держит устаревший кэш dir/FAT →  
флаг s_reenum_pending → в fm_update: detach → delay(100) → attach  
(как af_usb_reenumerate в референсе). Диск «пропадает и появляется» —  
штатно. Не делать во время TX (rt.is_transmitting → отложить).  
  
### Кэш Windows  
  
При ЛЮБОЙ смене геометрии бампать: s_vid в boot-секторе (формат даты  
0xYYYYMMDD) и строку ревизии в usb_msc.setID(..., "1.x"). Иначе Windows  
показывает старый том по кэшу.  

## 4. Транзакционное хранилище (flash_store)  
  
Последние 128 КБ flash: объекты (FOBJ_SET/TX/DEVICES/HWPASSPORT) ×  
8 слотов × 4 КБ. Слот: [данные][CRC32][seq][valid=0xA5 последним].  
Прерванная запись → слот невалиден → при скане берётся предыдущий.  
  
- Запись: flash_store_request(FREQ_*) → st_config_update →  
  flash_store_commit() → flash_store_write(FOBJ_*, fm_file_data,  
  fm_file_size). Каждый FREQ_* должен иметь ветку в commit — иначе флаг  
  висит вечно (FREQ_DEVICES — проверить!).  
- Чтение: fm_load_files() в fm_init() — flash_store_read() в буферы  
  файлов, len==0 → дефолты. Без этого конфиг пишется, но не переживает  
  ребут (BUG-002).  
- flash_log_append() отказывает при millis() < 5000 (core_sync не готов)  
  → boot-записи откладывать через флаг в fm_update (s_log_hdr_pending).  
- Любая flash-операция — только при припаркованном core1  
  (core_sync_park/unpark), иначе XIP-конфликт → зависание/ребут.  
  
## 5. Радиотракт  

- JTTY 4-FSK: jtty_codec (TEXT5, русский регистр) → jtty.cpp (тайминги  
  тонов в st_tx_active, вызывается из loop() и повторно после тяжёлых  
  веток — нельзя блокировать loop надолго).  
- Расписание: scheduler.cpp сверяет DS3231 с слотами/днями из SET.TXT →  
  ST_TX_PREPARE → ST_TX_ACTIVE → ST_TX_STOP.  
- rtc_valid=0 → TX заблокирована (контроль достоверности времени).  

- `vfo_iface.cpp` — единая точка: probe бэкендов, выбор активного,  
  failover при ошибке (посылка обрывается → `ST_ERROR_RECOVERY` → резерв).  
- `tonegen.cpp` — PIO-DDS: PIO-программа выдаёт меандр, дизер частоты  
  на core1 (`tg_poll`).  
- `vfo.cpp` — Si5351 по Wire1. Во время TX шина занята — `sensors_measure()`  
  пропускает замер молча (`beacon_i2c_busy()`), чтобы не оборвать посылку.  
- JTTY: `jtty_codec.cpp` (TEXT5, LTRS/FIGS, кириллица) → `jtty.cpp`  
  (тайминги тонов 4-FSK) → `vfo_set_freq()` на каждый тон.  
  
## 6. Климатическая телеметрия  
  
- sensors.cpp: скан шины (адреса AHT20 0x38, BMP/BME 0x76/0x77),  
  sensors_measure() → SensorData{temp, press, humid, valid}.  
- Питание датчиков через pin_pwr_bm: включаем всегда, выключаем только  
  на выделенной шине. Замер пропускается, если шина занята Si5351  
  (beacon_i2c_busy) — иначе обрыв посылки.  
- climate.cpp: периодический замер → статистика → fm_log_append() в  
  LOG.TXT. Для полного ТЗ добавить min/max/avg по давлению и влажности  
  (сейчас только температура).   
  
## 7. Питание и сон  
  
- `power.cpp`: отсечки питания датчиков и VFO между замерами/передачами.  
- `ST_SLEEP` — глубокий сон (сейчас отключён; при включении проверить  
  пробуждение и восстановление USB).  
  
## 8. Чек-лист воспроизведения ТЗ на новом устройстве  
  
1. platformio.ini: `board_build.usb_stack = tinyusb`, `-D USE_TINYUSB`.  
2. setup(): core_sync → flash_store → fm_init → fm_msc_register  
   (setUnitReady(true) до begin) → Serial.begin. Без явного  
   TinyUSBDevice.begin().  
3. FAT-образ: синтез FAT, RAM только для редактируемых файлов;  
   защита метаданных каталога (кластер — наш, размер — по владельцу);  
   зачистка LFN-сирот.  
4. Персистентность: слоты+CRC+seq+valid-last; read в fm_init;  
   каждый FREQ_* имеет ветку commit; вход в ST_CONFIG_UPDATE через  
   config_pending, не напрямую.  
5. Flash-операции: только после core_sync_init и millis()>=5000;  
   boot-записи — отложенные.  
6. Смена размеров файлов → пере-энумерация (detach/100мс/attach),  
   не во время TX.  
7. Смена геометрии → бамп s_vid + ревизии setID.  
8. Приёмка: FMTEST (mounted=1 ready=1), chkdsk до/после записи с ПК,  
   правка SET.TXT → ребут → значения сохранились, STATS (usb=1,  
   rtc_valid, vfo, backend), TXTEST/TXLOOP — посылка не рвётся  
   записями на диск.




# Кольцевой лог и отчёты (log_ring, report_store)  
  
### Кольцевой лог LOG.TXT (log_ring.cpp)  
  
- Окно `FS_LOG_FLASH_OFF` (512 КБ, 128 секторов): запись 32 Б, 128 записей/сектор,  
  16384 позиции (~114 суток при шаге 10 мин).  
- Erase-ahead: сектор `(write_sector+1)%128` всегда стёрт; стирание — сразу при  
  пересечении границы, в той же flash-safe сессии.  
- Восстановление: скан позиций, отброс невалидных (magic+CRC), `s_next_seq` по max.  
- `log_ring_append_at(epoch, ...)` — вариант с явным epoch для тестовых записей  
  (`LOGTEST n t0_x10 step_min`); обычный append берёт `rtc_epoch()`.  
- `log_ring_report(t0, t1, thr_x10, emit)` — статистика периода (avg/sigma/min/max/  
  trend) + эпизоды ниже порога (вход/выход, минимум, градусо-часы, скорости  
  подхода/отхода). Порог и температуры — в десятых °C, целыми.  
- `log_ring_epoch_to_dt()` / `lr_dt_to_epoch_pub()` — публичные конвертеры  
  epoch↔дата/время (нужны file_manager и serial_cmd; НЕ static).  
  
### Отчёты RPT_*.TXT (report_store.cpp)  
  
- Окно `FS_RPT_FLASH_OFF` (0x100000..0x13FFFF, 256 КБ, 64 сектора):  
  один отчёт = один сектор = заголовок 32 Б (`RptHdr`: magic/seq/epoch/name[12]/  
  len/crc32) + текст до `RPT_TEXT_MAX` (4064 Б).  
- Имя — ровно 12 байт БЕЗ NUL: `MM-DD_AA.TXT` (авто, раз в сутки в 15:00,  
  отчёт за последние 24 ч) / `MM-DD_NN.TXT` (ручной `REPORT ... SAVE`,  
  NN — счётчик в пределах суток). Дубль `AA` за день блокируется поиском  
  существующего имени.  
- Кольцо: переполнение стирает старейший; erase-ahead как у лога;  
  `s_dirty` → file_manager поднимает medium-changed.  
- Порог эпизодов авто-отчёта — ключ `REPORT_THR` в SET.TXT (десятые °C, дефолт 0).  
- Команды: `REPORT [период] [порогx10] [SAVE]`, `RPTLIST`, `RPTWIPE`.  
  
### FAT16: размещение отчётов на диске  
  
- Root dir расширен до 5 секторов (LBA 81..85, 80 записей): 6 постоянных файлов  
  + до 64 RPT_*. Записи 6..15 сектора 0 заполнены 0xE5 (не 0x00 — иначе хост  
  обрезает каталог до первого нулевого байта и не читает сектора 1..4).  
- Отчёт = 8 кластеров (4 КБ): `FM_RPT_CLUSTERS = RPT_SECTORS*8 = 512`,  
  цепочка в FAT — 8 кластеров на отчёт, dir-запись: `CL_RPT + k*8`, размер = len.  
- Dir-записи RPT_* синтезируются в `fm_rpt_dir_sector()` при чтении секторов  
  1..4; запись хоста в эти сектора проглатывается (кольцо управляет само).  
- Дата/время создания файла — из `epoch` заголовка через `log_ring_epoch_to_dt()`.  
  
### Правила, выведены из этой сессии  
  
- `%f` в `sscanf`/`printf` на ядре не слинкован (экономия): ввод/вывод дробных —  
  только целыми в десятых/сотых (`порогx10`, `sigma` в сотых).  
- Длительные циклы внутри `loop()` (>2 с: массовый erase, дампы) обязаны звать  
  `wd_report(WD_CH_MAIN_LOOP)` на каждой итерации — `wd_service()` не кормит,  
  пока канал main-loop «завис» (см. watchdog.cpp).  
- Эпизоды/интервалы по epoch: всегда проверять `end <= start` — тестовые записи  
  с немонотонным epoch дают unsigned-wrap длительности.  
- Синтетика LOGTEST с epoch «в будущем» встаёт в кольцо по seq и искажает  
  статистику — после отладки лог чистить.


2026-12-11  vfo_gpout: УКВ-несущая через PLL_USB+CLOCK_GPOUT без разгона  
            ядра; команды GPINIT/GPNEAR/GPRAW/GPOFF; защита GPRAW от  
            запуска без GPINIT (5f99e02)


2026-12-12  vfo_1tone: GPOUT-DDS на PLL_USB+CLOCK_GPOUT (GP21) —  
            единственный DDS-движок 8 кГц..256 МГц. Minimax-сетка  
            тонов, адаптивный d_min, динамический snap. Мода CW  
            (CWTX/CWLOOP, wpm). RTTY-декод полный до 144 МГц,  
            частичный до 225 МГц.  
  
# GPOUT-DDS (vfo_1tone.cpp) — архитектура  
  
- `pll_sys` разогнан до 192 МГц постоянно (vsel=1.15 В),  
  `vfo_1tone_enter()` из setup() до TinyUSB; `pll_usb` свободен для ВЧ.  
- Несущая: `pll_usb` → `clk_gpout` (делитель 24.8) → GP21.  
  Дизер MASH-1-1 в `vfo_1tone_poll()` на Core 1 пишет `clk_gpout.div`  
  каждую итерацию; `corr = carry1+carry2-prev` в младшие 8 бит делителя.  
- Солвер `find_nearest`: перебор refdiv×postdiv×fbdiv, скоринг  
  `aerr + (step_dist>>20) + (frac==0 && step!=0 ? 1<<30 : 0)`,  
  гейт `D ≥ min(16, pll_out_max/f)`, `step |= 1`.  
- Сетка (`prepare_grid`): minimax — `find_nearest` от каждого тона,  
  выбор `pll_out` с минимальным худшим `step_dist`; snap динамический  
  `min(1<<26, Δstep/4)`; `set_tone` без сброса накопителей —  
  фазово-непрерывный FSK.  
- Ключ CW: `vfo_1tone_key()` — ENABLE-бит `clk_gpout`.  
- Пределы: FSK стабилен при `D≥4` (≤~180 МГц); несущая/CW — до  
  `pll_out_max/D_min ≈ 375 МГц`; GPIO практически до ~200 МГц.  
  
# Мода CW (modes/cw.cpp)  
  
- `ntones=1`, `base_offset_mHz=0`; ключевание через `vfo_key()`.  
- `cw_encode`: текст → элементы (точка=1, тире=3, паузы 1/3/7 по  
  PARIS), `s_key[]`/`s_dur[]` в единицах dot; `symbol_us` не используется.  
- `cw_load_message(msg, wpm)`; `g_cw_wpm` — глобалка из CWTX/CWLOOP.  
- Команды: `CWTX <freq_hz> [WPM] <текст>`, `CWLOOP <freq_hz> [WPM] <текст>`.


