// ============================================================================  
// log_ring.cpp — кольцевой бинарный лог LOG.TXT во Flash RP2040 (512 КБ)  
//  
// Геометрия окна (FS_LOG_FLASH_OFF, 512 КБ, 128 секторов по 4 КБ):  
//   - запись 32 Б → 8 записей/страницу 256 Б → 128 записей/сектор;  
//   - 16384 позиции; при замере раз в 10 мин — ~114 суток истории.  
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
#include "../rtc.h"               // rtc_epoch, rtc_temperature_x10  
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
#include <math.h>  
  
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
static uint32_t s_count;          // число валидных записей (≤ LR_CAPACITY)  
static uint32_t s_synth_len;      // кэш размера CSV  
static bool     s_synth_dirty;    // кэш размера требует пересчёта  
  
static LogRec   s_queue[LR_QUEUE_LEN];    
static uint8_t  s_q_head, s_q_tail;   // кольцевая очередь RAM    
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
bool log_ring_append(int16_t t_cpu_x10, int16_t t_rtc_x10, int16_t t_clim_x10,      
                     uint16_t press_x10, uint16_t humid_x10) {      
  return log_ring_append_at(0, t_cpu_x10, t_rtc_x10, t_clim_x10,  
                            press_x10, humid_x10);  
}  
  
bool log_ring_append_at(uint32_t epoch,  
                        int16_t t_cpu_x10, int16_t t_rtc_x10, int16_t t_clim_x10,  
                        uint16_t press_x10, uint16_t humid_x10) {  
  LogRec rec;      
  memset(&rec, 0xFF, sizeof(rec));      // padding/reserved = 0xFF      
  rec.seq        = s_next_seq;      
  rec.epoch      = epoch ? epoch : rtc_epoch();      
  rec.t_cpu_x10  = t_cpu_x10;    
  rec.t_rtc_x10  = t_rtc_x10;    
  rec.t_clim_x10 = t_clim_x10;    
  rec.press_x10  = press_x10;    
  rec.humid_x10  = humid_x10;    
  rec.reserved   = 0xFFFF;    
  rec.crc32      = lr_crc32((const uint8_t*)&rec, 28);    
  
  // Flash недоступен во время TX — в очередь  
  if (rt.is_transmitting) {  
    uint8_t next = (s_q_head + 1) % LR_QUEUE_LEN;  
    if (next == s_q_tail) return false;          // очередь полна — замер теряется  
    s_queue[s_q_head] = rec;  
    s_q_head = next;  
    s_next_seq++;                                 // seq выдан — дырок нет  
    return true;  
  }  
  
  if (!lr_write_rec(&rec)) {  
    diag_event(EV_FLASH_ERROR, 5);  
    return false;  
  }  
  s_next_seq++;  
  return true;  
}  
  
void log_ring_flush_deferred() {    
  while (s_q_tail != s_q_head) {    
    if (rt.is_transmitting) return;              // TX начался — ждём дальше    
    if (!lr_write_rec(&s_queue[s_q_tail])) {    
      diag_event(EV_FLASH_ERROR, 6);    
      return;                                    // повторим в следующем цикле    
    }    
    s_q_tail = (s_q_tail + 1) % LR_QUEUE_LEN;    
  }    
  s_synth_dirty = true;   // страховка: любой путь записи → пересчёт размера    
}    
  
uint32_t log_ring_count() { return s_count; }  
  
// ----------------------------------------------------------------------------  
// Синтез LOG.TXT (CSV) — чистое чтение XIP, без Flash-операций  
// ----------------------------------------------------------------------------  
static void lr_fmt_x10(char* out, size_t n, int32_t v_x10, bool neg_na) {  
  if (neg_na && (v_x10 == INT16_MIN || v_x10 == UINT16_MAX)) {  
    snprintf(out, n, "NA");  
    return;  
  }  
  char tmp[12];  
  dtostrf(v_x10 / 10.0f, 0, 1, tmp);  
  snprintf(out, n, "%s", tmp);  
}  
  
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

// Одна строка записи в buf: CSV или таблица по hw_cfg.log_format.  
static uint32_t lr_rec_to_line(const LogRec* r, char* buf, uint32_t cap) {  
  char dt[12], tm[10], tc[12], tr[12], tl[12], pr[12], hu[12];  
  lr_fmt_epoch(dt, sizeof(dt), tm, sizeof(tm), r->epoch);  
  lr_fmt_x10(tc, sizeof(tc), r->t_cpu_x10,  true);  
  lr_fmt_x10(tr, sizeof(tr), r->t_rtc_x10,  true);  
  lr_fmt_x10(tl, sizeof(tl), r->t_clim_x10, true);  
  lr_fmt_x10(pr, sizeof(pr), r->press_x10,  true);    
  lr_fmt_x10(hu, sizeof(hu), r->humid_x10,  true);    
  int n;    
  if (hw_cfg.log_format == 1) {    
    // Таблица — человеческий вид: давление в мм рт.ст. (гПа × 0.750062)    
    char mm[12];    
    if (r->press_x10 == UINT16_MAX) {    
      snprintf(mm, sizeof(mm), "NA");    
    } else {    
      uint32_t mm_x10 = ((uint32_t)r->press_x10 * 75006 + 50000) / 100000;
      char tmp[12];    
      dtostrf(mm_x10 / 10.0f, 0, 1, tmp);    
      snprintf(mm, sizeof(mm), "%s", tmp);    
    }    
    n = snprintf(buf, cap, "| %-10s | %-8s | %6s | %6s | %6s | %7s | %6s |\r\n",    
                 dt, tm, tc, tr, tl, mm, hu);    
  } else {    
    n = snprintf(buf, cap, "%s,%s,%s,%s,%s,%s,%s\r\n",  
                 dt, tm, tc, tr, tl, pr, hu);  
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
    " Метео-маяк JTTY/RTTY: климатический лог, кольцевой буфер во Flash\r\n"    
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
      " Столбцы: дата, время - время выполнения замера (DS3231)\r\n"    
      "          t_cpu  - встроенный датчик RP2040, C\r\n"    
      "          t_rtc  - температура кристалла DS3231, C\r\n"    
      "          t_clim - климатический датчик (AHT20/BMP280), C\r\n"    
      "          mmHg   - давление, мм рт.ст. (хранится гПа x10)\r\n"    
      "          humid  - относительная влажность, %%\r\n"    
      "          NA     - датчик отсутствует / ошибка чтения\r\n"    
      "\r\n"    
      " Климатический лог (%lu записей):\r\n"    
      "+------------+----------+--------+--------+--------+---------+--------+\r\n"    
      "| дата       | время    | t_cpu  | t_rtc  | t_clim | mmHg    | humid  |\r\n"    
      "+------------+----------+--------+--------+--------+---------+--------+\r\n",    
      (unsigned long)s_count);    
  } else {    
    HDR_APPEND(    
      "\r\n Климатический лог (%lu записей):\r\n"    
      "# date,time,t_cpu_c,t_rtc_c,t_clim_c,press_hpa,humid_pct\r\n",    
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
// Отчёт за период: avg/σ/min/max/trend + эпизоды ниже порога (заморозки).    
// Сглаживание — скользящее среднее по 5 замерам; гистерезис 0.3°C;    
// эпизод короче 10 мин отбрасывается как шум.    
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

// Печать одного эпизода ниже порога; короче 10 мин — в счётчик отброшенных.    
static void lr_emit_episode(void (*emit)(const char*),      
                            uint32_t ep_start, uint32_t ep_end,      
                            int16_t ep_min, uint32_t ep_tmin,      
                            int16_t ep_start_v, int16_t ep_end_v,      
                            double ep_degmin,      
                            uint16_t* ep_day, uint16_t* ep_count,      
                            uint16_t* ep_short) {      
  const uint32_t MIN_EP = 600;   // 10 мин      
  // Немонотонный epoch (тест-записи "в будущем"): ep_end < ep_start даёт    
  // unsigned-wrap и мусорную длительность — пропускаем такой эпизод    
  if (ep_end <= ep_start) { (*ep_short)++; return; }    
  if (ep_end - ep_start < MIN_EP) { (*ep_short)++; return; }      
  
  char ln[160], d1[12], t1[10], dd[12], tt[10], te[10];      
  log_ring_epoch_to_dt(ep_start, d1, t1);    
  uint16_t day_key = ((uint8_t)d1[8] << 8) | (uint8_t)d1[9];   // "DD" целиком    
  if (day_key != *ep_day) {      
    *ep_day = day_key;      
    snprintf(ln, sizeof(ln), "\r\n -- %s --\r\n", d1);    
    emit(ln);    
  }    
  (*ep_count)++;    
  log_ring_epoch_to_dt(ep_tmin, dd, tt);    
  log_ring_epoch_to_dt(ep_end,  dd, te);    
  // Скорости в сотых °C/час, градусо-часы в десятых — целочисленно, без %f  
  long appr_x100 = (ep_tmin > ep_start)  
    ? (long)(ep_start_v - ep_min) * 360 / (long)(ep_tmin - ep_start) : 0;  
  long dep_x100 = (ep_end > ep_tmin)  
    ? (long)(ep_end_v - ep_min) * 360 / (long)(ep_end - ep_tmin) : 0;  
  long gh_x10 = lround(ep_degmin / 6.0);   // градусо-минуты → градусо-часы x10  
  snprintf(ln, sizeof(ln),  
    " %s %s..%s  %lu мин  min %d.%dC в %s  %s%ld.%ld град.ч  подход %s%ld.%02ld/ч отход %s%ld.%02ld/ч\r\n",  
    d1, t1, te, (unsigned long)((ep_end - ep_start) / 60),  
    ep_min / 10, abs(ep_min % 10), tt,  
    gh_x10 >= 0 ? "+" : "-", labs(gh_x10)/10, labs(gh_x10%10),  
    appr_x100 >= 0 ? "+" : "-", labs(appr_x100)/100, labs(appr_x100%100),  
    dep_x100 >= 0 ? "+" : "-", labs(dep_x100)/100, labs(dep_x100%100));  
  emit(ln);  
}    

void log_ring_report(uint32_t t0, uint32_t t1, int16_t thr_x10,    
                     void (*emit)(const char*)) {    
  char ln[110], d1[12], t_ [10], d2[12], t2[10];    
  const int16_t HYST = 3;              // 0.3°C    
  const uint32_t MIN_EP = 600;         // 10 мин    
    
  int16_t win[5]; uint8_t wn = 0, wp = 0;    
  uint32_t cnt = 0, na = 0, first_e = 0, last_e = 0;    
  double sum = 0, sumsq = 0;    
  int16_t vmin = INT16_MAX, vmax = INT16_MIN, first_v = 0, last_v = 0;    
  uint32_t t_vmin = 0, t_vmax = 0;    
    
  bool in_ep = false;    
  uint32_t ep_start = 0, ep_tmin = 0, ep_end = 0;    
  int16_t ep_min = INT16_MAX, ep_start_v = 0, ep_end_v = 0;    
  double ep_degmin = 0;    
  uint16_t ep_day = 0xFFFF;      
  uint16_t ep_count = 0, ep_short = 0;    
    
  emit("=======================================================================\r\n");  
  if (t0 == 0 && t1 == UINT32_MAX) {  
    emit(" Отчёт за период: весь лог\r\n");  
  } else {  
    log_ring_epoch_to_dt(t0, d1, t_); log_ring_epoch_to_dt(t1, d2, t2);  
    snprintf(ln, sizeof(ln), " Отчёт за период: %s %s .. %s %s\r\n", d1, t_, d2, t2);  
    emit(ln);  
  }  
  emit("=======================================================================\r\n");    
    
  LogRec r;    
  for (uint32_t i = 0; i < s_count; i++) {    
    if (!lr_kth_rec(i, &r)) continue;    
    if (r.epoch < t0 || r.epoch > t1) continue;    
    cnt++;      
    if (r.t_clim_x10 == INT16_MIN) { na++; continue; }      
    int16_t v = r.t_clim_x10;      
    if (!first_e) { first_e = r.epoch; first_v = v; }      
    last_e = r.epoch; last_v = v;      
    sum += v; sumsq += (double)v * v;    
    if (v < vmin) { vmin = v; t_vmin = r.epoch; }    
    if (v > vmax) { vmax = v; t_vmax = r.epoch; }    
    // скользящее окно 5    
    win[wp] = v; wp = (wp + 1) % 5; if (wn < 5) wn++;    
    if (wn < 5) continue;    
    int32_t acc = 0; for (uint8_t j = 0; j < 5; j++) acc += win[j];    
    int16_t sm = (int16_t)(acc / 5);    
    // эпизоды ниже порога с гистерезисом    
    if (!in_ep && sm < thr_x10 - HYST) {    
      in_ep = true; ep_start = r.epoch; ep_start_v = sm;    
      ep_min = sm; ep_tmin = r.epoch; ep_degmin = 0;    
    }    
    if (in_ep) {      
      if (sm < ep_min) { ep_min = sm; ep_tmin = r.epoch; }      
      if (sm < thr_x10) ep_degmin += (thr_x10 - sm) / 10.0;  // градусо-минуты      
      if (sm > thr_x10 + HYST) {      
        in_ep = false; ep_end = r.epoch; ep_end_v = sm;      
        lr_emit_episode(emit, ep_start, ep_end, ep_min, ep_tmin,      
                        ep_start_v, ep_end_v, ep_degmin,      
                        &ep_day, &ep_count, &ep_short);      
      }      
    }      
  }      
  if (in_ep) {   // незакрытый эпизод — конец = последняя запись периода    
    ep_end = last_e; ep_end_v = last_v;      
    lr_emit_episode(emit, ep_start, ep_end, ep_min, ep_tmin,      
                    ep_start_v, ep_end_v, ep_degmin,      
                    &ep_day, &ep_count, &ep_short);      
  }      
    
  emit("\r\n Статистика периода:\r\n");    
  if (cnt) {    
    double avg = sum / cnt;    
    double var = sumsq / cnt - avg * avg;    
    log_ring_epoch_to_dt(t_vmin, d1, t_); log_ring_epoch_to_dt(t_vmax, d2, t2);    
    if (t0 == 0) {  
      // ALL: покрытие в абсолютном времени — first_e/last_e реальные epoch  
      char df[12], tf[10], dl[12], tl[10];  
      log_ring_epoch_to_dt(first_e, df, tf);  
      log_ring_epoch_to_dt(last_e,  dl, tl);  
      snprintf(ln, sizeof(ln),  
        "  записей=%lu  NA=%lu  покрытие %s %s .. %s %s\r\n",  
        (unsigned long)cnt, (unsigned long)na, df, tf, dl, tl);  
    } else {  
      snprintf(ln, sizeof(ln), "  записей=%lu  NA=%lu  покрытие %lu..%lu мин\r\n",  
        (unsigned long)cnt, (unsigned long)na,  
        (unsigned long)((first_e - t0)/60), (unsigned long)((last_e - t0)/60));  
    }  
    emit(ln);  
    // Без %f — float-printf не слинкован. Форматируем целочисленно.  
    long avg_x10 = lround(avg);                       // avg уже в десятых  
    long sig_x100 = var > 0 ? lround(sqrt(var) * 10.0) : 0;  // sigma в сотых °C  
    long tr_x10 = last_v - first_v;  
    snprintf(ln, sizeof(ln), "  avg=%ld.%ld C  sigma=%ld.%02ld  min=%d.%d (%s %s)  max=%d.%d (%s %s)\r\n",  
      avg_x10/10, labs(avg_x10%10),  
      sig_x100/100, labs(sig_x100%100),  
      vmin/10, abs(vmin%10), d1, t_, vmax/10, abs(vmax%10), d2, t2);  
    emit(ln);  
    snprintf(ln, sizeof(ln), "  trend=%s%ld.%ld C  эпизодов=%u (отброшено <10мин: %u)\r\n",  
      tr_x10 >= 0 ? "+" : "-", labs(tr_x10)/10, labs(tr_x10%10),  
      ep_count, ep_short);  
    emit(ln);    
  } else emit("  нет записей в периоде\r\n");    
}    

uint32_t log_ring_seq_next() { return s_next_seq; }  