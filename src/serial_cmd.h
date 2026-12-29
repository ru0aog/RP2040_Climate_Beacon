#pragma once
// ============================================================================
// src/serial_cmd.h — командный интерфейс и KISS-приёмник по USB CDC / BT (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Назначение и спецификация модуля:
//   - Неблокирующий посимвольный разбор текстовых команд диагностики, настройки,
//     управления передачей и загрузки файлов (GTXWRITE / GSETWRITE / GPIC);
//   - Автоматическое переключение приёма на двоичный протокол KISS TNC
//     (0xC0 ... 0xC0) в системном режиме SYS_MODE_APRS с выходом по 0xC0 0xFF 0xC0;
//   - Работа через общий поток вывода g_cmd_io (USB CDC Serial и/или BT SPP).
//
// Зависимости (для экспорта в сторонние проекты):
//   - Файлы: src/config.h, src/beacon_state.h, src/board_init.h, src/rtc.h,
//            src/diagnostics.h, src/scheduler.h, src/keyer.h,
//            src/storage/file_manager.h, src/storage/flash_store.h,
//            src/storage/config_parser.h, src/storage/log_ring.h,
//            src/modes/mode_iface.h, src/vfo/vfo.h, src/vfo/si5351_driver.h,
//            src/vfo/vfo_dds.h, src/vfo/vfo_pdds.h, src/sensors/sensors.h,
//            src/gps/gps.h, src/bt/bt_uart.h, src/ui/gui_cmd.h, src/ui/gui_status.h
//   - Аппаратура/шины: USB CDC (TinyUSB) и UART (Bluetooth JDY-33)
//
// Порядок использования (API):
//   1. serial_cmd_init() — печать стартового баннера при инициализации и при
//      открытии терминала хостом (DTR);
//   2. serial_cmd_poll() — регулярный вызов в loop() для вычитывания буферов
//      USB CDC и Bluetooth UART без блокировки главного цикла.
// ============================================================================

  
#include <Arduino.h>  
  
void serial_cmd_init(void);   // печать приглашения/баннера  
void serial_cmd_poll(void);   // посимвольный разбор, вызывать из loop()  