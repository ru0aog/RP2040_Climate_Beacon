#pragma once
// ============================================================================
// src/storage/log_ring.h — кольцевой климатический лог во Flash (cpp + h)
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ----------------------------------------------------------------------------
// Спецификация:
//  - Кольцевой журнал фиксированных 32-байтных записей (seq + epoch + 5
//    метеопараметров + резерв + CRC32) с проверкой целостности при скане;
//  - Инвариант опережающего стирания (erase-ahead): следующий сектор
//    стирается заранее при пересечении границы сектора, исключая задержки
//    при записи и обеспечивая устойчивость к обрыву питания;
//  - Отложенная запись через RAM-очередь во время активной передачи и
//    безопасное выполнение Flash-операций с парковкой второго ядра;
//  - Потоковый синтез текстового журнала LOG.TXT (CSV или таблица с давлением
//    в мм рт. ст.) и аналитических отчётов за период с расчётом градусо-часов
//    и эпизодов ниже порога без выделения больших буферов в RAM.
//
// Зависимости:
//   - Файлы: src/storage/flash_store.h, src/storage/config_parser.h,
//            src/rtc.h, src/beacon_state.h, src/diagnostics.h,
//            src/trx/core_sync.h, src/config.h, src/board_init.h
//            (<hardware/flash.h>, <hardware/sync.h>, <math.h>)
//   - Аппаратура/шины: внешняя QSPI Flash микроконтроллера RP2040
//
// Порядок использования (API):
//   1. log_ring_init() — сканирование кольца, восстановление указателя записи
//      и проверка состояния стирания в setup() после инициализации Flash;
//   2. log_ring_append() / log_ring_append_at() — запись усреднённого замера
//      климата в журнал (или в RAM-очередь при активной передаче);
//   3. log_ring_flush_deferred() — сброс накопленной очереди во Flash в режиме
//      ожидания главного цикла;
//   4. log_ring_synth_len() / log_ring_synth() — потоковая выдача LOG.TXT;
//   5. log_ring_report() — потоковая генерация отчёта за период [t0, t1].
// ============================================================================

#include <Arduino.h>

// ----------------------------------------------------------------------------
// Запись кольца — 32 байта, 8 записей на страницу 256 Б, 128 на сектор 4 КБ
// ----------------------------------------------------------------------------
struct LogRec {
  uint32_t seq;           // монотонный номер записи (физический порядок)
  uint32_t epoch;         // unix time замера (календарное время, может быть 0)
  int16_t  t_cpu_x10;     // температура CPU (ADC4), °C×10; INT16_MIN = NA
  int16_t  t_rtc_x10;     // температура DS3231, °C×10; INT16_MIN = NA
  int16_t  t_clim_x10;    // климатический датчик, °C×10; INT16_MIN = NA
  uint16_t press_x10;     // давление, гПа×10; UINT16_MAX = NA
  uint16_t humid_x10;     // влажность, %×10; UINT16_MAX = NA
  uint16_t reserved;      // резерв (0xFFFF)
  uint8_t  padding[8];    // резерв расширения формата (0xFF)
  uint32_t crc32;         // CRC32 первых 28 байт
};
static_assert(sizeof(LogRec) == 32, "LogRec must be 32 bytes");

// ----------------------------------------------------------------------------
// API
// ----------------------------------------------------------------------------

// Инициализация: скан кольца (CRC + max(seq)), восстановление write pointer
// и состояния erase-ahead. Вызывать из setup() после flash_store_init().
void log_ring_init();

// Поставить климатический замер в лог. Значения в формате LogRec (°C×10,
// гПа×10, %×10); INT16_MIN / UINT16_MAX = NA. Если Flash недоступен (TX) —
// запись уходит в RAM-очередь и доезжает через log_ring_flush_deferred().
bool log_ring_append(int16_t t_cpu_x10, int16_t t_rtc_x10, int16_t t_clim_x10,
                     uint16_t press_x10, uint16_t humid_x10);

// Вариант с явным epoch — для LOGTEST (синтетика с разнесённым временем).
// epoch=0 -> подставляется rtc_epoch().
bool log_ring_append_at(uint32_t epoch,
                        int16_t t_cpu_x10, int16_t t_rtc_x10, int16_t t_clim_x10,
                        uint16_t press_x10, uint16_t humid_x10);

// Совместимость с потоком событий diagnostics.cpp (системные события EV_*
// пишутся в RAM-журнал диагностики и не засоряют климатический ряд).
bool log_ring_append_ev(uint8_t event, uint8_t arg, uint32_t aux);
bool log_ring_append_ev_at(uint32_t epoch, uint8_t event, uint8_t arg, uint32_t aux);

// Сбросить отложенные записи во Flash. Вызывать из st_idle() каждый цикл.
void log_ring_flush_deferred();

// Число валидных записей в кольце (после скана).
uint32_t log_ring_count();

// Размер синтезируемого LOG.TXT в байтах (кэш, обновляется при append/scan).
uint32_t log_ring_synth_len();

// Синтез LOG.TXT: скопировать в buf до len байт CSV/таблицы, начиная с offset.
uint32_t log_ring_synth(uint32_t offset, uint8_t* buf, uint32_t len);

uint32_t log_ring_seq_next(void);   // следующий seq (для диагностики/LOGTEST)
uint32_t log_ring_dropped(void);    // замеры, потерянные при полной TX-очереди

// Отчёт за период [t0,t1] (epoch UTC): статистика + эпизоды ниже порога.
// thr_x10 — порог в °C×10 (0 = 0.0°C). emit вызывается построчно (CRLF).
void log_ring_report(uint32_t t0, uint32_t t1, int16_t thr_x10,
                     void (*emit)(const char*));

// Парсинг даты/времени в epoch и обратное форматирование (для REPORT и др.)
uint32_t lr_dt_to_epoch_pub(int y, int mo, int d, int h, int mi, int s);
void log_ring_epoch_to_dt(uint32_t epoch, char* date, char* tim);  // date[12], tim[10]

