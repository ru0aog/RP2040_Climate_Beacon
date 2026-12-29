// ============================================================================  
// src/storage/log_ring.cpp — кольцевой бинарный лог LOG.TXT во Flash RP2040 (512 КБ)  
//  
// Геометрия окна (FS_LOG_FLASH_OFF, 512 КБ, 128 секторов по 4 КБ):  
//   - запись 32 Б → 8 записей/страницу 256 Б → 128 записей/сектор;    
//   - 16384 позиции; журнал событий маяка (diag_event):      
//     BOOT, TX_START/FINISH/ABORT, STATE_CHANGE, RTC_ERROR, FLASH_ERROR;  
//   - aux = uptime_s на момент события (корреляция с [DIAG Ns] в Serial);
//  
// Erase-ahead (инвариант): сектор (write_sector + 1) % 128 всегда стёрт.  
// Стирание выполняется СРАЗУ при пересечении границы сектора записью —  
// в той же flash-safe сессии, не лениво. Запас в один стёртый сектор  
// (256 записей) даёт время на отсрочку во время TX.  
//  
// Восстановление после ребута: скан всех позиций, отброс пустых (0xFF)  
// и битых (CRC32), write pointer = позиция после записи с max(seq).  
// Обрыв питания при записи → полузаписанная запись не проходит CRC →  
// игнорируется, предыдущие целы.  
//  
// Flash-операции — только через FLASH-SAFE EXECUTE: Core 1 припаркован,  
// IRQ off, erase/program из SRAM (__not_in_flash_func), flush cache.  
// ============================================================================  
  
#include "log_ring.h"  
#include "flash_store.h"          // FS_LOG_FLASH_OFF, FS_LOG_FLASH_LEN, FS_SECTOR_SIZE  
#include "../rtc.h"               // rtc_epoch
#include "../beacon_state.h"      // rt.is_transmitting  
#include "../diagnostics.h"       // diag_event  
#include "../trx/core_sync.h"     // core_sync_park_core1
#include "config_parser.h"        // hw_cfg.log_format
#include "../config.h"            // BCN_NAME, BCN_VER, BCN_DAT  
#include "../board_init.h"        // board_devices_table(), board_devices_table_len()
#include <hardware/flash.h>       // flash_range_erase/program, FLASH_PAGE_SIZE  
#include <hardware/sync.h>        // save_and_disable_interrupts  
#include <string.h>  
#include <stdio.h>  

// ----------------------------------------------------------------------------  
// Геометрия кольца  
// ----------------------------------------------------------------------------  
#define LR_WINDOW_BYTES   FS_LOG_FLASH_LEN              // 512 КБ  
#define LR_SECTORS        (LR_WINDOW_BYTES / FS_SECTOR_SIZE)   // 128  
#define LR_REC_SIZE       32u  
#define LR_RECS_PER_SECTOR (FS_SECTOR_SIZE / LR_REC_SIZE)      // 128  
#define LR_CAPACITY       (LR_SECTORS * LR_RECS_PER_SECTOR)    // 16384  
#define LR_XIP            (XIP_BASE + FS_LOG_FLASH_OFF)  
  
// Очередь отложенных записей (TX / недоступный Core 1)  
#define LR_QUEUE_LEN      8u  
  
// ----------------------------------------------------------------------------  
// Состояние  
// ----------------------------------------------------------------------------  
static uint32_t s_write_pos;      // позиция следующей записи [0..LR_CAPACITY)  
static uint32_t s_next_seq;       // seq следующей записи
static bool     s_inited = false;
static uint32_t s_count;          // число валидных записей (≤ LR_CAPACITY)  
static uint32_t s_synth_len;      // кэш размера CSV  
static bool     s_synth_dirty;    // кэш размера требует пересчёта  
  
static LogRec   s_queue[LR_QUEUE_LEN];      
static uint8_t  s_q_head, s_q_tail;   // кольцевая очередь RAM      
static uint32_t s_q_dropped;          // события, потерянные при полной очереди
static uint8_t  s_last_fmt = 0xFF;    // последний применённый log_format  
static uint32_t s_last_dt_len = 0;    // длина таблицы устройств в шапке  

// Адаптер к lr_fmt_epoch: отчётный код зовёт log_ring_epoch_to_dt(epoch, d, t)    
void log_ring_epoch_to_dt(uint32_t epoch, char* date, char* tim);  

// Смена LOG_FORMAT или состава устройств меняет длину синтеза → инвалидировать.  
// Вызывать в начале log_ring_synth_len()/log_ring_synth().      
static void lr_check_fmt() {  
  uint32_t dtl = board_devices_table_len();  
  if (hw_cfg.log_format != s_last_fmt || dtl != s_last_dt_len) {  
    s_last_fmt = hw_cfg.log_format;  
    s_last_dt_len = dtl;  
    s_synth_dirty = true;  
  }  
}  
  
// ----------------------------------------------------------------------------  
// CRC32 (та же полиномиальная таблица, что в flash_store.cpp)  
// ----------------------------------------------------------------------------  
static uint32_t lr_crc32(const uint8_t* d, uint32_t len) {  
  uint32_t crc = 0xFFFFFFFF;  
  for (uint32_t i = 0; i < len; i++) {  
    crc ^= d[i];  
    for (uint8_t b = 0; b < 8; b++)  
      crc = (crc >> 1) ^ (0xEDB88320 & -(int32_t)(crc & 1));  
  }  
  return ~crc;  
}  
  
// ----------------------------------------------------------------------------  
// Flash-примитивы — FLASH-SAFE EXECUTE (по образцу flash_store.cpp)  
// ----------------------------------------------------------------------------  
static void __not_in_flash_func(lr_do_erase)(uint32_t offs) {  
  flash_range_erase(offs, FS_SECTOR_SIZE);  
}  
static void __not_in_flash_func(lr_do_program)(uint32_t offs,  
                                               const uint8_t* page) {  
  flash_range_program(offs, page, FLASH_PAGE_SIZE);  
}  
  
// Стирание сектора окна. offs — смещение от начала окна, кратно 4 КБ.  
static bool lr_erase_sector(uint32_t offs) {  
  if (!core_sync_park_core1(100)) return false;  
  uint32_t irq = save_and_disable_interrupts();  
  lr_do_erase(FS_LOG_FLASH_OFF + offs);  
  flash_flush_cache();  
  restore_interrupts(irq);  
  core_sync_unpark_core1();  
  return true;  
}  
  
// Программирование одной страницы 256 Б. page — полный буфер страницы.  
static bool lr_program_page(uint32_t offs, const uint8_t* page) {  
  if (!core_sync_park_core1(100)) return false;  
  uint32_t irq = save_and_disable_interrupts();  
  lr_do_program(FS_LOG_FLASH_OFF + offs, page);  
  flash_flush_cache();  
  restore_interrupts(irq);  
  core_sync_unpark_core1();  
  return true;  
}  
  
// ----------------------------------------------------------------------------  
// Доступ к записям через XIP  
// ----------------------------------------------------------------------------  
static const LogRec* lr_rec_at(uint32_t pos) {  
  return (const LogRec*)(LR_XIP + pos * LR_REC_SIZE);  
}  
  
static bool lr_rec_empty(const LogRec* r) {  
  return r->seq == 0xFFFFFFFF && r->crc32 == 0xFFFFFFFF;  
}  
  
static bool lr_rec_valid(const LogRec* r) {    
  if (lr_rec_empty(r)) return false;    
  if (r->magic != LR_MAGIC || r->fmt_ver != LR_FMT_VER) return false;  // чужой формат  
  return r->crc32 == lr_crc32((const uint8_t*)r, 28);    
}
  
// ----------------------------------------------------------------------------  
// Скан кольца: max(seq) → write pointer; проверка инварианта erase-ahead  
// ----------------------------------------------------------------------------  
void log_ring_init() {  
  s_write_pos = 0;  
  s_next_seq  = 0;  
  s_count     = 0;  
  s_q_head = s_q_tail = 0;    
  s_q_dropped = 0;
  s_synth_dirty = true;  
  
  uint32_t best_seq = 0, best_pos = 0;  
  bool have = false;  
  for (uint32_t i = 0; i < LR_CAPACITY; i++) {  
    const LogRec* r = lr_rec_at(i);  
    if (!lr_rec_valid(r)) continue;  
    s_count++;  
    if (!have || (int32_t)(r->seq - best_seq) > 0) {  // seq с wraparound  
      best_seq = r->seq;  
      best_pos = i;  
      have = true;  
    }  
  }  
  if (have) {  
    s_write_pos = (best_pos + 1) % LR_CAPACITY;  
    s_next_seq  = best_seq + 1;  
  }  
  
  // Инвариант erase-ahead: сектор после write-сектора должен быть стёртым.  
  // Если обрыв питания случился между записью и erase — дотираем сейчас.  
  uint32_t next_sec = ((s_write_pos / LR_RECS_PER_SECTOR) + 1) % LR_SECTORS;  
  const uint32_t* p = (const uint32_t*)(LR_XIP + next_sec * FS_SECTOR_SIZE);  
  bool erased = true;  
  for (uint32_t i = 0; i < FS_SECTOR_SIZE / 4; i++)  
    if (p[i] != 0xFFFFFFFF) { erased = false; break; }  
  if (!erased) lr_erase_sector(next_sec * FS_SECTOR_SIZE);  
  s_inited = true;
}  
  
// ----------------------------------------------------------------------------  
// Запись одной записи во Flash (без очереди — вызывать когда Flash доступен)  
// ----------------------------------------------------------------------------  
static bool lr_write_rec(const LogRec* rec) {  
  uint32_t byte_off = s_write_pos * LR_REC_SIZE;  
  uint32_t page_off = byte_off & ~(FLASH_PAGE_SIZE - 1);  
  uint32_t in_page  = byte_off - page_off;  
  
  // Страница 256 Б = 8 записей: read-modify-write, чтобы не затереть соседей  
  uint8_t page[FLASH_PAGE_SIZE];  
  memcpy(page, (const uint8_t*)(LR_XIP + page_off), FLASH_PAGE_SIZE);  
  memcpy(page + in_page, rec, LR_REC_SIZE);  
  if (!lr_program_page(page_off, page)) return false;  
  
  // Пересекли границу сектора → erase-ahead следующего сектора СРАЗУ  
  uint32_t new_pos = (s_write_pos + 1) % LR_CAPACITY;  
  if ((new_pos % LR_RECS_PER_SECTOR) == 0) {  
    uint32_t next_sec = ((new_pos / LR_RECS_PER_SECTOR) + 1) % LR_SECTORS;  
    if (!lr_erase_sector(next_sec * FS_SECTOR_SIZE)) {  
      diag_event(EV_FLASH_ERROR, 4);   // не фатально: запас ещё есть  
    }  
  }  
  
  s_write_pos = new_pos;  
  if (s_count < LR_CAPACITY) s_count++;  
  s_synth_dirty = true;  
  return true;  
}  
  
// ----------------------------------------------------------------------------    
// Публичный append: собрать LogRec, во Flash или в очередь    
// ----------------------------------------------------------------------------    
static bool s_lr_busy = false;   // защита от рекурсии: diag_event внутри log_ring  
  
bool log_ring_append_ev(uint8_t event, uint8_t arg, uint32_t aux) {  
  if (!s_inited) return false;
  return log_ring_append_ev_at(0, event, arg, aux);  
}  
  
bool log_ring_append_ev_at(uint32_t epoch, uint8_t event, uint8_t arg, uint32_t aux) {  
  (void)epoch; (void)event; (void)arg; (void)aux;
  return true; // запись журнала во Flash отключена
  if (!s_inited) return false;
  if (s_lr_busy) return false;              // EV_FLASH_ERROR из самого log_ring — не зацикливаемся  
  LogRec rec;  
  memset(&rec, 0xFF, sizeof(rec));          // padding/reserved = 0xFF  
  rec.magic   = LR_MAGIC;  
  rec.fmt_ver = LR_FMT_VER;  
  rec.event   = event;  
  rec.arg     = arg;  
  rec.seq     = s_next_seq;  
  rec.epoch   = epoch ? epoch : rtc_epoch();  
  rec.aux     = aux;  
  rec.crc32   = lr_crc32((const uint8_t*)&rec, 28);  
  
  // Flash недоступен во время TX — в очередь  
  if (rt.is_transmitting) {  
    uint8_t next = (s_q_head + 1) % LR_QUEUE_LEN;    
    if (next == s_q_tail) { s_q_dropped++; return false; }  // очередь полна
    s_queue[s_q_head] = rec;  
    s_q_head = next;  
    s_next_seq++;  
    return true;  
  }  
  
  s_lr_busy = true;  
  bool ok = lr_write_rec(&rec);  
  s_lr_busy = false;  
  if (!ok) {  
    diag_event(EV_FLASH_ERROR, 5);  
    return false;  
  }  
  s_next_seq++;    
  return true;    
}    
    
void log_ring_flush_deferred() {  
  if (s_lr_busy) return;                         // не входим из diag_event внутри записи  
  s_lr_busy = true;  
  while (s_q_tail != s_q_head) {      
    if (rt.is_transmitting) { s_lr_busy = false; return; }  
    if (!lr_write_rec(&s_queue[s_q_tail])) {      
      s_lr_busy = false;  
      diag_event(EV_FLASH_ERROR, 6);      
      return;                                    // повторим в следующем цикле      
    }      
    s_q_tail = (s_q_tail + 1) % LR_QUEUE_LEN;      
  }      
  s_lr_busy = false;  
  s_synth_dirty = true;   // страховка: любой путь записи → пересчёт размера      
}      
  
uint32_t log_ring_count() { return s_count; }    
  
// Число событий, потерянных при переполнении TX-очереди (для stats).  
uint32_t log_ring_dropped() { return s_q_dropped; }  
  
// ----------------------------------------------------------------------------  
// Синтез LOG.TXT (CSV) — чистое чтение XIP, без Flash-операций  
// ----------------------------------------------------------------------------  
  
// Дата и время из epoch в два буфера; 0 или нефизичное → "NA"  
static void lr_fmt_epoch(char* d_out, size_t dn, char* t_out, size_t tn,  
                         uint32_t epoch) {  
  if (epoch < 1704067200UL || epoch > 4102444800UL) {  // 2024..2100  
    snprintf(d_out, dn, "NA");  
    snprintf(t_out, tn, "NA");  
    return;  
  }  
  uint32_t days = epoch / 86400, rem = epoch % 86400;  
  uint16_t y = 1970;  
  while (true) {  
    uint16_t dy = ((y % 4 == 0 && y % 100 != 0) || y % 400 == 0) ? 366 : 365;  
    if (days < dy) break;  
    days -= dy; y++;  
  }  
  static const uint8_t md[12] = {31,28,31,30,31,30,31,31,30,31,30,31};  
  uint8_t mo = 0;  
  uint8_t dim = ((y % 4 == 0 && y % 100 != 0) || y % 400 == 0) ? 29 : 28;  
  while (days >= (mo == 1 ? dim : md[mo])) { days -= (mo == 1 ? dim : md[mo]); mo++; }  
  snprintf(d_out, dn, "%04u-%02u-%02u", y, mo + 1, (uint8_t)days + 1);  
  snprintf(t_out, tn, "%02u:%02u:%02u",  
           (uint8_t)(rem / 3600), (uint8_t)((rem % 3600) / 60), (uint8_t)(rem % 60));  
}  

void log_ring_epoch_to_dt(uint32_t epoch, char* date, char* tim) {  
  lr_fmt_epoch(date, 12, tim, 10, epoch);  
}  

// Имя события по коду EV_* (diagnostics.h). Неизвестное → "EV_nnn".  
static const char* lr_ev_name(uint8_t ev, char* tmp, size_t n) {  
  switch (ev) {  
    case EV_BOOT:           return "BOOT";  
    case EV_WATCHDOG_RESET: return "WATCHDOG_RESET";  
    case EV_STATE_CHANGE:   return "STATE_CHANGE";  
    case EV_TX_START:       return "TX_START";  
    case EV_TX_FINISH:      return "TX_FINISH";  
    case EV_TX_ABORT:       return "TX_ABORT";  
    case EV_RTC_ERROR:      return "RTC_ERROR";  
    case EV_FLASH_ERROR:    return "FLASH_ERROR";  
    case EV_SELFTEST_OK:    return "SELFTEST_OK";  
    case EV_VFO_DDS_READY:  return "VFO_DDS_READY";  
    default:  
      snprintf(tmp, n, "EV_%u", ev);  
      return tmp;  
  }  
}  
  
// Одна строка записи в buf: CSV или таблица по hw_cfg.log_format.  
static uint32_t lr_rec_to_line(const LogRec* r, char* buf, uint32_t cap) {  
  char dt[12], tm[10], evn[16];  
  lr_fmt_epoch(dt, sizeof(dt), tm, sizeof(tm), r->epoch);  
  const char* ev = lr_ev_name(r->event, evn, sizeof(evn));  
  int n;  
  if (hw_cfg.log_format == 1) {  
    n = snprintf(buf, cap, "| %-10s | %-8s | %5lu | %-14s | %3u | %10lu |\r\n",  
                 dt, tm, (unsigned long)r->seq, ev, r->arg,  
                 (unsigned long)r->aux);  
  } else {  
    n = snprintf(buf, cap, "%s,%s,%lu,%s,%u,%lu\r\n",  
                 dt, tm, (unsigned long)r->seq, ev, r->arg,  
                 (unsigned long)r->aux);  
  }  
  return (n > 0) ? (uint32_t)n : 0;  
}  
  
// Позиция i-й по счёту валидной записи в хронологическом порядке (по seq).  
// Кольцо: старейшая = (write_pos - count + i + CAP) % CAP при полном кольце;  
// при неполном — записи идут от 0 подряд, но после wrap возможны дыры.  
// Надёжный путь: собрать валидные позиции и отсортировать по seq вставками  
// нельзя (16К записей) — поэтому идём от write_pos назад по кольцу.  
static uint32_t s_iter_idx;     // позиция следующей записи для итератора    
static uint32_t s_iter_k;       // k, на котором итератор остановился    
static bool     s_iter_valid;   // итератор инициализирован    
  
static bool lr_kth_rec(uint32_t k, LogRec* out) {    
  if (k >= s_count) return false;    
    
  // Последовательное чтение (k = prev+1) — продолжаем с позиции итератора,    
  // иначе — переинициализация на старейшую запись    
  if (!s_iter_valid || k != s_iter_k) {    
    s_iter_idx = (s_write_pos + LR_CAPACITY - s_count) % LR_CAPACITY;    
    s_iter_valid = true;    
  }    
    
  for (uint32_t tries = 0; tries < LR_CAPACITY; tries++) {    
    const LogRec* r = lr_rec_at(s_iter_idx);    
    s_iter_idx = (s_iter_idx + 1) % LR_CAPACITY;    
    if (lr_rec_valid(r)) {    
      *out = *r;    
      s_iter_k = k + 1;    
      return true;    
    }    
  }    
  s_iter_valid = false;    
  return false;    
}    
  
// Заголовок LOG.TXT: плата/версия + конфигурация + легенда + шапка таблицы.  
// Собирается в статический буфер; пересобирается при смене log_format  
// (вызывается из lr_recalc_synth_len/log_ring_synth после lr_check_fmt).  
static char s_hdr[2048];   // шапка: баннер + устройства + легенда + заголовок таблицы    
    
// Безопасное дописывание в шапку: snprintf возвращает "сколько ХОТЕЛИ    
// записать", а не "сколько записали" — при переполнении n убегал бы за    
// sizeof(s_hdr) и следующий snprintf писал в чужую RAM (обрезка данных,    
// перезапуски). Макрос клампит n к реально записанному.    
#define HDR_APPEND(...) do { \
    size_t rem_ = sizeof(s_hdr) - (size_t)n; \
    int w_ = snprintf(s_hdr + n, rem_, __VA_ARGS__); \
    if (w_ > 0) n += ((size_t)w_ < rem_) ? w_ : (int)rem_ - 1; \
  } while (0)    
    
static const char* lr_header() {      
  static const char* names[6] =    
    {"Si5351", "DS3231", "BME/BMP", "AHT20", "AT24Cxx", "резерв"};    
    
  int n = 0;    
  HDR_APPEND(  
    "=======================================================================\r\n"  
    " %s  v%s  (%s)\r\n"  
    " Маяк JTTY/RTTY/RSID/CW: журнал событий, кольцевой буфер во Flash\r\n"  
    "=======================================================================\r\n"  
    "\r\n"  
    " Подключённые устройства:\r\n",  
    BCN_NAME, BCN_VER, BCN_DAT);
    
  // DEVICES.TBL: 6 слотов по 5 байт [found, bus, sda, scl, addr]    
  const uint8_t* dt = board_devices_table();    
  uint32_t dlen = board_devices_table_len();    
  uint8_t shown = 0;    
  for (uint8_t i = 0; i < 6 && i * 5 + 5 <= dlen; i++) {    
    const uint8_t* d = dt + i * 5;    
    if (d[0] == 0) continue;   // слот пуст    
    HDR_APPEND("   %-8s  SDA=%-2u SCL=%-2u Wire%u  addr 0x%02X\r\n",    
               names[i], d[2], d[3], d[1], d[4]);    
    shown++;    
  }    
  if (!shown)    
    HDR_APPEND("   (нет)\r\n");    
    
  if (hw_cfg.log_format == 1) {  
    HDR_APPEND(  
      "\r\n"  
      " Столбцы: дата/время - время события (UTC)\r\n"  
      "          seq   - порядковый номер записи\r\n"  
      "          событие - код события (см. EV_* в diagnostics.h)\r\n"  
      "          arg   - аргумент события (код состояния/причины)\r\n"  
      "          aux   - контекст (частота Гц, uptime мс и т.п.)\r\n"  
      "\r\n"  
      " Журнал событий (%lu записей):\r\n"  
      "+------------+----------+-------+----------------+-----+------------+\r\n"      
      "| дата       | время    | seq   | событие        | arg | aux        |\r\n"      
      "+------------+----------+-------+----------------+-----+------------+\r\n", 
      (unsigned long)s_count);  
  } else {  
    HDR_APPEND(  
      "\r\n Журнал событий (%lu записей):\r\n"  
      "# date,time,seq,event,arg,aux\r\n",  
      (unsigned long)s_count);  
  } 
  return s_hdr;    
}    
  
// Точный размер синтеза: заголовок + сумма длин строк (пересчёт по dirty)  
static void lr_recalc_synth_len() {  
  uint32_t len = strlen(lr_header());  
  char line[96];  
  LogRec r;  
  for (uint32_t i = 0; i < s_count; i++) {  
    if (!lr_kth_rec(i, &r)) continue;  
    len += lr_rec_to_line(&r, line, sizeof(line));  
  }  
  s_synth_len = len;  
  s_synth_dirty = false;  
}  
  
uint32_t log_ring_synth_len() {    
  lr_check_fmt();    
  if (s_synth_dirty) lr_recalc_synth_len();    
  return s_synth_len;    
}    
    
uint32_t log_ring_synth(uint32_t offset, uint8_t* buf, uint32_t len) {      
  lr_check_fmt();      
  if (s_synth_dirty) lr_recalc_synth_len();      
  // НЕ обрезаем по s_synth_len: он может отставать от s_count    
  // (запись добавилась после пересчёта, dirty ещё не обработан).    
  // Генерируем пока есть записи — конец данных = конец итератора.    
    
  // Потоковая сборка: генерируем строки и копируем пересечение с [offset, +len)    
  const char* hdr = lr_header();    
  uint32_t pos = 0, copied = 0;  
  uint32_t hdr_len = strlen(hdr);  
  if (offset < hdr_len) {  
    uint32_t n = hdr_len - offset;  
    if (n > len) n = len;  
    memcpy(buf, hdr + offset, n);  
    copied = n;  
  }  
  pos = hdr_len;  
  
  char line[96];  
  LogRec r;  
  for (uint32_t i = 0; i < s_count && copied < len; i++) {    
    if (!lr_kth_rec(i, &r)) continue;    
    uint32_t llen = lr_rec_to_line(&r, line, sizeof(line));
    if (offset + copied < pos + llen) {  
      uint32_t start = (offset + copied > pos) ? (offset + copied - pos) : 0;  
      uint32_t n = llen - start;  
      if (n > len - copied) n = len - copied;  
      memcpy(buf + copied, line + start, n);  
      copied += n;  
    }  
    pos += llen;  
  }  
  return copied;  
}

// ----------------------------------------------------------------------------    
// Парсинг даты/времени в epoch (LOGTEST, внешние вызовы).
// ----------------------------------------------------------------------------    
uint32_t lr_dt_to_epoch_pub(int y, int mo, int d, int h, int mi, int s) {      
  int yy = y - (mo <= 2);    
  int era = (yy >= 0 ? yy : yy - 399) / 400;    
  unsigned yoe = (unsigned)(yy - era * 400);    
  unsigned doy = (153u * (mo + (mo > 2 ? -3 : 9)) + 2) / 5 + d - 1;    
  unsigned doe = yoe * 365 + yoe/4 - yoe/100 + doy;    
  long days = era * 146097L + (long)doe - 719468L;    
  return (uint32_t)(days * 86400L + h*3600L + mi*60L + s);    
}

uint32_t log_ring_seq_next() { return s_next_seq; }
