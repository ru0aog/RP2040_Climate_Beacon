# AGENTS.MD — указания агентам

Проект: RP2040_Climate_Beacon. Ядро: earlephilhower/arduino-pico.
Адрес проекта: https://github.com/ru0aog/RP2040_Climate_Beacon
Стек: Adafruit TinyUSB (CDC `Serial` + MSC `Adafruit_USBD_MSC`).  
Эталон: RP2040_audio_dsp (`src/af_usb.cpp`, `src/af_fm.cpp`), RP2040_beaconV1. 

# Правила поднятия USB-стека (TinyUSB: CDC + MSC)  
 
Эти правила выведены из реальных багов (см. BUGS.MD). Нарушение любого  
пункта уже приводило к: отсутствию COM-порта, отсутствию диска,  
«Неправильный размер элемента» в chkdsk, порче каталога хостом.

Пункты 1–2 — критичные (их нарушение убивало и порт, и диск), 5–7 — целостность FAT, 8 — flash, 9 — сборка.
  
## 1. Порядок инициализации в setup() — строго  
  
    core_sync_init();      // 1. парковка core1 — ДО любых flash-операций  
    flash_store_init();    // 2. скан слотов/окон flash  
    fm_init();             // 3. построение образа диска (boot/dir/defaults)  
    fm_msc_register();     // 4. регистрация MSC-дескрипторов + setUnitReady(true)  
    Serial.begin(115200);  // 5. энумерация: внутри вызывает TinyUSBDevice.begin()  
  
- НИКОГДА не вызывать `TinyUSBDevice.begin()` явно до `Serial.begin()`.  
  CDC-интерфейс регистрируется внутри `Serial.begin()`. Если стек уже  
  запущен — CDC не попадает в дескрипторы: нет COM-порта, а битая  
  композитная конфигурация роняет энумерацию целиком (нет и диска).  
- MSC-дескрипторы регистрируются ДО энумерации (`usb_msc.begin()`  
  внутри `fm_msc_register()`), иначе интерфейс не попадёт в конфигурацию.  
- Образ диска строится ДО регистрации: хост может читать сектора  
  сразу при энумерации.  
  
## 2. setUnitReady — один раз, до begin()  
  
    usb_msc.setID("RP2040", "Climate Disk", "1.1");  
    usb_msc.setCapacity(FM_SECTOR_COUNT, FM_SECTOR_SIZE);  
    usb_msc.setReadWriteCallback(msc_read_cb, msc_write_cb, msc_flush_cb);  
    usb_msc.setUnitReady(true);   // ДО begin(), как в af_usb.cpp  
    usb_msc.begin();  
  
- `setUnitReady(true)` до `usb_msc.begin()` → диск появляется одним  
  событием вместе с COM-портом.  
- `setUnitReady(false)` + отложенный `setUnitReady(true)` → для Windows  
  это «карта вставлена позже»: сначала порт, потом отдельно диск.  
- Вызов `setUnitReady()` до `usb_msc.begin()` из другого места  
  (например из `fm_init()`) теряется — `begin()` переинициализирует  
  состояние. Ready ставить только внутри регистрации.  
  
## 3. В loop() — обязательно  
  
    TinyUSBDevice.task();   // каждую итерацию — без него стек не обслуживается  
  
## 4. Колбэки монтирования — обязательно  
  
    void tud_mount_cb(void)   { rt.usb_connected = true;  }  
    void tud_umount_cb(void)  { rt.usb_connected = false; }  
    void tud_suspend_cb(bool) { rt.usb_connected = false; }  
    void tud_resume_cb(void)  { rt.usb_connected = true;  }  
  
Без них `rt.usb_connected` всегда false → логика сна/питания считает  
кабель выдернутым при воткнутом USB.  
  
## 5. Запись каталога от хоста — метаданные наши, не хоста  
  
В `msc_write_cb` при записи сектора каталога:  
  
- Сохранить байты 26–31 (first_cluster + size) наших записей ДО memcpy,  
  восстановить ПОСЛЕ — хост пишет dir по своему кэшу, чужой размер  
  ломает соответствие с синтезируемой FAT → chkdsk «bad size».  
- Чужие записи (SVI и т.п.) помечать 0xE5, и вместе с ними — идущие  
  перед ними подряд LFN-записи (attr 0x0F), иначе chkdsk видит  
  «повреждённый длинный элемент папки» (см. `dir_fix_foreign` в af_fm.cpp).  
- Записи в boot/FAT/dir НЕ должны триггерить парсер конфигурации —  
  только записи в data-область SET/TX (иначе цикл парсинг→перемонт).  
  
## 6. Смена размера файла → пере-энумерация  
  
У хоста закэшированы dir+FAT. При изменении размера (рост LOG.TXT):  
  
    if (TinyUSBDevice.mounted()) {  
      TinyUSBDevice.detach();  
      delay(100);  
      TinyUSBDevice.attach();  
    }  
  
- Вызывать из loop-контекста (флаг + обработка в `fm_update()`),  
  НЕ из MSC-колбэка и НЕ во время TX (`rt.is_transmitting` → отложить).  
- Диск при этом «пропадает и появляется» — это штатно, так же в референсе.  
  
## 7. Кэш Windows — бампать идентификаторы при смене геометрии  
  
Windows кэширует dir/FAT по серийнику устройства и Volume ID.  
При ЛЮБОМ изменении геометрии/раскладки диска:  
  
- `s_vid` в boot-секторе — новое значение (у нас — дата, 0xYYYYMMDD);  
- строка ревизии в `usb_msc.setID(..., "1.x")` — инкремент.  
  
## 8. Flash-операции — только после core_sync и millis() >= 5000  
  
- `flash_log_append()` отказывает при `millis() < 5000` — не вызывать  
  из `fm_init()`/boot-пути; откладывать через флаг в `fm_update()`.  
- Любая запись во flash требует припаркованный core1 → `core_sync_init()`  
  до `flash_store_init()`.  
  
## 9. platformio.ini  
  
    board_build.usb_stack = tinyusb  
    board_build.usb_mesh  = tinyusb  
    build_flags = -D USE_TINYUSB  
  
Без `board_build.usb_stack` на свежих ядрах может собраться Pico SDK  
USB-стек, где Adafruit_TinyUSB MSC не работает.  
  
## 10. Диагностика после прошивки  
  
- `FMTEST` → `mounted=1 ready=1`, размеры файлов в пределах резервов;  
- `chkdsk d:` — до и после записи на диск с ПК: ошибок быть не должно;  
- запись `SET.TXT` с ПК → через ~1 с дебаунса применяется конфиг;  
- рост LOG.TXT → диск сам перемонтируется, хост видит новый размер.  



## Правила Flash-хранилища и виртуального диска  
  
1. **Append-окно для потоковых данных.** Журналы/телеметрию не хранить  
   в слотах flash_store — выделить append-окно (заголовок с magic +  
   данные, длина восстанавливается сканом при boot). Заголовок писать  
   один раз — повторная program той же страницы невозможна (биты 0→1)  
   и затирает начало данных.  
  
2. **Flash-операции — только после готовности Core 1.** Все  
   erase/program (включая первичную заливку дефолтов) — из loop() или  
   отложенно, когда core_sync уже крутится. В setup() до запуска  
   core1_main парковка Core 1 невозможна → deadlock.  
  
3. **Watchdog-каналы: suspend по умолчанию, отчёт на переходах.**  
   Канал автомата стартует suspended; переход в рабочее состояние —  
   wd_resume, в спящее (IDLE/SLEEP/TX_ACTIVE) — wd_suspend. Иначе  
   либо ложные сбросы в состояниях ожидания, либо вечный suspend  
   без защиты.  
  
4. **Сон только по событию монтирования USB.** usb_connected  
   выставлять в tud_mount_cb/tud_umount_cb, а не по MSC-трафику —  
   хост может не писать в диск минутами, и плата уснёт с живым  
   портом. Проверять power_sleep_allowed() при каждом изменении  
   условий сна.  
  
5. **Один источник истины для геометрии и типов.** Константы  
   (FM_SECTOR_COUNT, FM_FAT_SECTORS, FS_SLOTS, FS_LOG_MAGIC) — только  
   в хедере; в .cpp не дублировать. При смене формата (FAT12→FAT16)  
   пересчитывать ВСЕ производные: размер FAT (entries = сектора×256  
   для FAT16), DIR_LBA, DATA_START, кластеры файлов, комментарии-  
   карты. Рассинхрон хедер/cpp = часы отладки.  
  
6. **Типовые ошибки сборки — расшифровка:**  
   - «function-definition is not allowed here» / «функция с областью  
     видимости в пределах блока» → незакрытая } в функции ВЫШЕ;  
   - «control reaches end of non-void function» → return попал  
     внутрь тела цикла вместо позиции после него;  
   - «X was not declared» после рефакторинга → искать переименование  
     в хедере (FM_FILE_COUNT→FM_COUNT), а не в .cpp;  
   - «undefined reference» после переписывания модуля → сверять  
     ВСЕ extern-объявления с реальными сигнатурами (cfg_parse_set  
     vs config_parse_set).  
  
7. **Ресурсы в прошивке.** Бинарники (GIF и пр.) — через генератор  
   bin2h.py → static const массив; JPG сначала конвертировать в GIF.  
   Размер ≤ резерва кластеров в s_files — страховать  
   static_assert(shem_gif_len <= FM_GIF_CLUSTERS * FM_SECTOR_SIZE).  
   Не коммитить сгенерированные .h в tools/ и архивы (.rar) в src/.  





