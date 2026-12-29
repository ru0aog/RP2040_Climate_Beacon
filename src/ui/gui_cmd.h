#pragma once
// ============================================================================
// src/ui/gui_cmd.h — машинный протокол обмена с панелью управления (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Спецификация:
//  - Текстово-блочный командный интерфейс для ПК-панели и мобильного клиента
//    поверх активного канала ввода-вывода (USB CDC или Bluetooth SPP);
//  - Управление ручной передачей во всех supported-модах с автоподбором кода
//    RSID, оперативной сменой частоты, реверса полосы и параметров модема APRS;
//  - Пакетное чтение и атомарная запись конфигурационных файлов TX.TXT и
//    SET.TXT с передачей карты занятых пинов периферии и коммитом во Flash;
//  - Посекторный обмен пользовательскими изображениями SSTV в Base64 со
//    стиранием, записью и верификацией секторов Flash.
//
// Зависимости (для экспорта в сторонние проекты):
//   - Файлы: src/ui/gui_status.h, src/beacon_state.h, src/trx/tx_seq.h,
//            src/modes/mode_iface.h, src/vfo/vfo.h, src/storage/file_manager.h,
//            src/storage/flash_store.h, src/storage/config_parser.h,
//            src/board_init.h, src/disp/oled.h, src/gps/gps.h,
//            src/watchdog.h, src/bt/bt_uart.h (<Adafruit_TinyUSB.h>)
//   - Аппаратура/шины: транспортный поток команд g_cmd_io (USB CDC / UART)
//
// Порядок использования (API):
//   1. Вызывается диспетчером CLI (serial_cmd) при поступлении машинных
//      команд с префиксом G* и STMON;
//   2. Использует общий буфер g_txt_work_buf (4 КБ) строго из потока Core 0.
// ============================================================================

#include <stdint.h>
  
// GTX <мода> <freq_hz> [парам] <текст> — универсальная посылка.  
// Мода: CW|JTTY|RTTY|HELL|WHELL. Парам: WPM для CW, бод[,разнос] для RTTY.  
void gui_cmd_gtx(char* arg);  
// STMON [0|1] — вкл/выкл телеметрию [ST]  
void gui_cmd_stmon(char* arg);
// GREV [0|1] — вкл/выкл глобальное зеркалирование тонов всех многотоновых мод (LSB/USB)
void gui_cmd_grev(char* arg);
// GFREQ [freq_hz] — чтение/сохранение рабочей частоты [FREQ_PANEL] в SET.TXT
void gui_cmd_gfreq(char* arg);
// GAPRS [freq_hz] [baud] — чтение/оперативная установка частоты и скорости модема АПРС (KISS TNC) в ОЗУ
void gui_cmd_gaprs(char* arg);
// GTXREAD — выдача содержимого TX.TXT между <<TX_BEGIN>> и <<TX_END>>
void gui_cmd_gtxread(void);
// GTXWRITE — запись нового содержимого TX.TXT в RAM + парсер + Flash
bool gui_cmd_gtxwrite_commit(const uint8_t* data, uint32_t len);
// GSETREAD — выдача содержимого SET.TXT между <<SET_BEGIN>> и <<SET_END>>
void gui_cmd_gsetread(void);
// GSETWRITE — запись нового содержимого SET.TXT в RAM + парсер + Flash
bool gui_cmd_gsetwrite_commit(const uint8_t* data, uint32_t len);
// GGPS — компактный машинный статус GPS для панели управления
void gui_cmd_ggps(void);
// GPIC W|R|INFO — прямая загрузка и чтение слотов картинок SSTV по USB CDC
void gui_cmd_gpic(char* arg);

// Общий рабочий буфер 4 КБ для текстовых операций SET.TXT / TX.TXT (только Core 0)
extern char g_txt_work_buf[4096];



