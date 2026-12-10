// ============================================================================  
// file_manager.cpp — FAT16 виртуальный диск 10 МБ + TinyUSB MSC  
// По образцу af_fm.cpp (RP2040_audio_dsp): FAT синтезируется формулой,  
// в RAM только boot+dir+SET+TX+DEVICES (~19 КБ).  
//   LBA 0        boot  
//   LBA 1..80    FAT (80 секторов — синтез)  
//   LBA 81..85   root dir (5 секторов, 80 записей: 6 постоянных + до 64 RPT_*)    
//   LBA 86..101  SET.TXT      (16 кл = 8 КБ резерв)    
//   LBA 102..117 TX.TXT       (16 кл = 8 КБ)    
//   LBA 118..165 README.TXT   (48 кл = 24 КБ, rodata)    
//   LBA 166..421 SHEM.GIF     (256 кл = 128 КБ, rodata)    
//   LBA 422..425 DEVICES.TBL  (4 кл = 2 КБ)    
//   LBA 426..3497 LOG.TXT     (3072 кл = 1.5 МБ, синтез из кольца)    
//   LBA 3498..4009 RPT_*.TXT  (512 кл = 256 КБ, по 8 кл = 4 КБ на отчёт)      
//   LBA 4010..   свободный пул ~8 МБ (записи проглатываются)      
// ============================================================================  
  
#include "file_manager.h"
#include "flash_store.h"
#include "log_ring.h"
#include "report_store.h"
#include "../diagnostics.h"  
#include "../beacon_state.h"  
#include "config_parser.h"
#include "shem_gif.h"          // shem_gif[] / shem_gif_len  
#include <Adafruit_TinyUSB.h>  
  
static void fm_dir_set_size(FmFileId id, uint32_t size);    
static void fm_load_files();    
  
// ----------------------------------------------------------------------------  
// Геометрия FAT16  
// ----------------------------------------------------------------------------  
#define FM_DIR_SECTORS    5u                             // 80 записей: 6 + 64 RPT + запас  
#define FM_DIR_LBA        (1u + FM_FAT_SECTORS)          // 81    
#define FM_DATA_START     (FM_DIR_LBA + FM_DIR_SECTORS)  // 86    
  
// Кластер = 1 сектор, нумерация с 2. Резервы под файлы:  
#define FM_SET_CLUSTERS     16u    // 8 КБ  
#define FM_TX_CLUSTERS      16u    // 8 КБ  
#define FM_README_CLUSTERS  48u    // 24 КБ  
#define FM_GIF_CLUSTERS     256u   // 128 КБ — реальная схема ~103 КБ  
#define FM_DEVICES_CLUSTERS 4u     // 2 КБ  
#define FM_LOG_CLUSTERS     3072u  // 1.5 МБ — вся таблица при полном кольце  
                                   // (16384 записей x ~78 Б + шапка ~1.3 МБ)  
  
#define FM_SET_LBA     FM_DATA_START                                   // 82  
#define FM_TX_LBA      (FM_SET_LBA + FM_SET_CLUSTERS)                  // 98  
#define FM_README_LBA  (FM_TX_LBA + FM_TX_CLUSTERS)                    // 114  
#define FM_GIF_LBA     (FM_README_LBA + FM_README_CLUSTERS)            // 162  
#define FM_DEVICES_LBA (FM_GIF_LBA + FM_GIF_CLUSTERS)                  // 418  
#define FM_LOG_LBA     (FM_DEVICES_LBA + FM_DEVICES_CLUSTERS)          // 426    
#define FM_RPT_LBA     (FM_LOG_LBA + FM_LOG_CLUSTERS)                  // 3498      
#define FM_RPT_CLUSTERS (RPT_SECTORS * 8u)                           // 512 — 8 кл (4 КБ) на отчёт    
#define FM_FREE_LBA    (FM_RPT_LBA + FM_RPT_CLUSTERS)                  // 4010      
  
// Первые кластеры (нумерация с 2):  
#define CL_SET     2u  
#define CL_TX      (CL_SET + FM_SET_CLUSTERS)              // 18  
#define CL_README  (CL_TX + FM_TX_CLUSTERS)                // 34  
#define CL_GIF     (CL_README + FM_README_CLUSTERS)        // 82  
#define CL_DEVICES (CL_GIF + FM_GIF_CLUSTERS)              // 338  
#define CL_LOG     (CL_DEVICES + FM_DEVICES_CLUSTERS)      // 342    
#define CL_RPT     (CL_LOG + FM_LOG_CLUSTERS)              // 3414 — первый кластер отчётов  
  
// ----------------------------------------------------------------------------  
// Таблица файлов  
// ----------------------------------------------------------------------------  
  
static const FmFile s_files[FM_COUNT] = {  
  { "SET     TXT", CL_SET,     FM_SET_CLUSTERS,     FM_SET_LBA,     FM_SET_CLUSTERS*512u,     false },  
  { "TX      TXT", CL_TX,      FM_TX_CLUSTERS,      FM_TX_LBA,      FM_TX_CLUSTERS*512u,      false },  
  { "README  TXT", CL_README,  FM_README_CLUSTERS,  FM_README_LBA,  FM_README_CLUSTERS*512u,  true  },  
  { "SHEM    GIF", CL_GIF,     FM_GIF_CLUSTERS,     FM_GIF_LBA,     FM_GIF_CLUSTERS*512u,     true  },  
  { "DEVICES TBL", CL_DEVICES, FM_DEVICES_CLUSTERS, FM_DEVICES_LBA, FM_DEVICES_CLUSTERS*512u, false },  
  { "LOG     TXT", CL_LOG,     FM_LOG_CLUSTERS,     FM_LOG_LBA,     FM_LOG_CLUSTERS*512u,     true  },  
};  
  
// RAM: boot + dir + SET + TX + DEVICES (~19 КБ). FAT/README/SHEM/LOG — синтез.  
static uint8_t  s_boot[FM_SECTOR_SIZE];  
static uint8_t  s_dir[FM_SECTOR_SIZE];  
static uint8_t  s_set[FM_SET_CLUSTERS * FM_SECTOR_SIZE];  
static uint8_t  s_tx[FM_TX_CLUSTERS * FM_SECTOR_SIZE];  
static uint8_t  s_devices[FM_DEVICES_CLUSTERS * FM_SECTOR_SIZE];  
  
static Adafruit_USBD_MSC usb_msc;    
static bool     s_ready = false;    
static uint32_t s_vid = 0x20261211;   // bump: геометрия изменилась (dir 5 сек, RPT)    
static bool     s_media_changed  = false;  // размер LOG изменился → medium-changed
static bool     s_reenum_pending = false;  // команда REENUM → полный detach/attach

// Флаги активности ПК (extern в file_manager.h)    
volatile bool     pc_file_written = false;      // SET/TX изменены → стоп TX + парсер    
volatile uint8_t  pc_written_regions = 0;       // битовая маска FM_REGION_*    
volatile uint32_t last_msc_write_time = 0;      // millis() последней записи хоста    
  
// Генераторы/парсеры — config_parser.cpp  
extern void           fm_default_set_txt(uint8_t* buf, uint32_t* out_len);    
extern void           fm_default_tx_txt(uint8_t* buf, uint32_t* out_len);    
extern void           fm_default_readme_txt(uint8_t* buf, uint32_t* out_len);    
extern void           fm_default_devices(uint8_t* buf, uint32_t* out_len);    
extern const uint8_t* fm_readme_data(uint32_t* len);    
extern bool           cfg_parse_set(const uint8_t* data, uint32_t len, HwConfig* hw);    
extern bool           cfg_parse_tx (const uint8_t* data, uint32_t len, TxConfig* tx);    
extern const uint8_t* board_devices_table();  
extern uint32_t       board_devices_table_len();  
  
// ----------------------------------------------------------------------------  
// FAT16 — синтез (записи 2 Б, EOC 0xFFFF)  
// ----------------------------------------------------------------------------  
static uint16_t fat_entry(uint16_t n) {  
  if (n == 0) return 0xFFF8;              // media + EOC  
  if (n == 1) return 0xFFFF;  
  for (uint8_t i = 0; i < FM_COUNT; i++) {    
    uint16_t cl = s_files[i].first_cluster;    
    if (n >= cl && n < cl + s_files[i].clusters)    
      return (n == cl + s_files[i].clusters - 1) ? 0xFFFF : (uint16_t)(n + 1);    
  }    
  // Отчёты: k-й отчёт (от старейшего) занимает 8 кластеров CL_RPT+k*8..+7  
  // (1 flash-сектор 4 КБ = 8 кластеров по 512 Б), цепочка линейная  
  if (n >= CL_RPT && n < CL_RPT + report_store_count() * 8u) {  
    uint16_t rel = n - CL_RPT;  
    return ((rel & 7) == 7) ? 0xFFFF : (uint16_t)(n + 1);  
  }  
  return 0;                               // свободный пул    
}  
  
static void fat_sector(uint32_t lba, uint8_t* buf) {  
  uint32_t base = (lba - 1) * 256;        // 256 записей по 2 Б на сектор  
  for (uint32_t i = 0; i < 256; i++) {  
    uint16_t v = fat_entry((uint16_t)(base + i));  
    buf[i * 2]     = (uint8_t)v;          // byte-wise: буфер TinyUSB  
    buf[i * 2 + 1] = (uint8_t)(v >> 8);   // может быть невыровнен  
  }  
}  
  
// ----------------------------------------------------------------------------  
// Boot + каталог  
// ----------------------------------------------------------------------------  
static void fm_build_boot() {  
  uint8_t* b = s_boot;  
  memset(b, 0, FM_SECTOR_SIZE);  
  b[0] = 0xEB; b[1] = 0x3C; b[2] = 0x90;  
  memcpy(&b[3], "MSDOS5.0", 8);  
  b[11] = 0x00; b[12] = 0x02;             // 512 Б/сектор  
  b[13] = 1;                              // 1 сектор/кластер  
  b[14] = 1;  b[15] = 0;                  // reserved  
  b[16] = 1;                              // FAT count  
  b[17] = 80; b[18] = 0;                  // root entries = 80 (5 секторов)    
  const uint16_t ts16 = (uint16_t)FM_SECTOR_COUNT;   // 20480 < 65536  
  memcpy(&b[19], &ts16, 2);  
  b[21] = 0xF8;                           // media  
  const uint16_t fat_sz = (uint16_t)FM_FAT_SECTORS;  
  memcpy(&b[22], &fat_sz, 2);             // sectors/FAT = 80  
  b[24] = 1;  b[25] = 0;                  // spt  
  b[26] = 1;  b[27] = 0;                  // heads  
  b[36] = 0x80; b[38] = 0x29;  
  memcpy(&b[39], &s_vid, 4);  
  memcpy(&b[43], "CLIMATE    ", 11);      // 7 букв + 4 пробела = 11, без \0  
  memcpy(&b[54], "FAT16   ", 8);  
  b[510] = 0x55; b[511] = 0xAA;  
}  
  
static void dir_entry(uint8_t* e, const char* name83, uint16_t cl, uint32_t size) {  
  memset(e, 0, 32);  
  memcpy(e, name83, 11);  
  e[11] = 0x20;                           // archive  
  memcpy(e + 26, &cl, 2);  
  memcpy(e + 28, &size, 4);  
}  
  
static void fm_build_dir() {      
  memset(s_dir, 0, sizeof(s_dir));      
  for (uint8_t i = 0; i < FM_COUNT; i++)      
    dir_entry(&s_dir[i * 32], s_files[i].name83, s_files[i].first_cluster, 0);      
  // Записи 6..15 — 0xE5 (удалённые), НЕ 0x00: нулевая запись = конец каталога,    
  // Windows прекратит скан и не прочитает dir-сектора 1..4 с RPT_*    
  for (uint8_t i = FM_COUNT; i < 16; i++)      
    s_dir[i * 32] = 0xE5;      
}      
  
// Синтез dir-сектора 1..4: записи RPT_*.TXT из report_store (k-й от старейшего    
// → кластер CL_RPT+k). Имя из заголовка отчёта уже в формате 8.3 с точкой —    
// убрать точку и дополнить пробелами до 11.    
static void fm_rpt_dir_sector(uint8_t sec_idx, uint8_t* buf) {    
  memset(buf, 0, FM_SECTOR_SIZE);    
  for (uint8_t i = 0; i < 16; i++) {    
    uint8_t k = (uint8_t)((sec_idx - 1) * 16 + i);   // записи 16..79 → k 0..63      
    char name[12]; uint32_t epoch, len; const uint8_t* text;    
    if (!report_store_get(k, name, &epoch, &text, &len)) break;    
    uint8_t* e = buf + i * 32;      
    memset(e, ' ', 11);      
    // Имя 12 байт БЕЗ NUL, формат фиксированный "MM-DD_AA.TXT":      
    // базовое имя — байты 0..7 (до точки на поз. 8), расширение — 9..11      
    uint8_t p = 0;      
    for (uint8_t c = 0; c < 8 && name[c] != '.'; c++) e[p++] = name[c];      
    memcpy(e + 8, name + 9, 3);              // "TXT"      
    e[11] = 0x20;                          // archive    
    uint16_t cl = (uint16_t)(CL_RPT + k * 8u);   // 8 кластеров на отчёт  
    memcpy(e + 26, &cl, 2);    
    memcpy(e + 28, &len, 4);    
    // Дата/время из epoch — поля 14..17 (время/дата создания), FAT-формат    
    extern void log_ring_epoch_to_dt(uint32_t, char*, char*);    // уже есть в log_ring.cpp    
    char d[12], t[10];    
    log_ring_epoch_to_dt(epoch, d, t);           // "YYYY-MM-DD", "HH:MM:SS"    
    uint16_t ftime = (uint16_t)(((t[0]-'0')*10+(t[1]-'0')) << 11)
                   | (uint16_t)(((t[3]-'0')*10+(t[4]-'0')) << 5)
                   | (uint16_t)(((t[6]-'0')*10+(t[7]-'0')) >> 1);
    uint16_t fdate = (uint16_t)((((d[0]-'0')*1000+(d[1]-'0')*100+(d[2]-'0')*10+(d[3]-'0')) - 1980) << 9)
                   | (uint16_t)(((d[5]-'0')*10+(d[6]-'0')) << 5)    
                   | (uint16_t)((d[8]-'0')*10+(d[9]-'0'));    
    memcpy(e + 14, &ftime, 2);    
    memcpy(e + 16, &fdate, 2);    
    memcpy(e + 22, &ftime, 2);             // last write    
    memcpy(e + 24, &fdate, 2);    
  }    
}    
  
static void fm_dir_set_size(FmFileId id, uint32_t size) {  
  memcpy(&s_dir[id * 32 + 28], &size, 4);  
}  
  
// ----------------------------------------------------------------------------  
// Данные файлов  
// ----------------------------------------------------------------------------  
static uint8_t* file_data_ptr(FmFileId id) {  
  switch (id) {  
    case FM_SET:     return s_set;  
    case FM_TX:      return s_tx;  
    case FM_DEVICES: return s_devices;  
    case FM_LOG:     return nullptr;    // содержимое синтезируется log_ring_synth()
    default:         return nullptr;      // README/SHEM — rodata  
  }  
}  
  
// Загрузка файлов: сначала flash (FOBJ_*), при отсутствии валидного слота —  
// дефолты. Без этого конфиг писался во flash, но никогда не читался обратно:  
// после ребута SET/TX/DEVICES всегда были дефолтными (BUG-002).  
static void fm_load_files() {    
  uint32_t len;      
  
  len = flash_store_read(FOBJ_SET, s_set, sizeof(s_set));      
  if (len == 0) fm_default_set_txt(s_set, &len);      
  fm_dir_set_size(FM_SET, len);        
  cfg_parse_set(s_set, len, &hw_cfg);   // применить сохранённый конфиг при boot:  
                                        // LOG_FORMAT и др. влияют на synth_len  
                                        // до первой энумерации (BUG: LOG.TXT  
                                        // показывал CSV-размер при таблице)  
    
  len = flash_store_read(FOBJ_TX, s_tx, sizeof(s_tx));      
  if (len == 0) fm_default_tx_txt(s_tx, &len);      
  fm_dir_set_size(FM_TX, len);        
  cfg_parse_tx(s_tx, len, &tx_cfg);     // расписание/частоты — сразу, не ждать  
                                        // записи хоста  
  
  len = flash_store_read(FOBJ_DEVICES, s_devices, sizeof(s_devices));    
  if (len == 0) fm_default_devices(s_devices, &len);    
  fm_dir_set_size(FM_DEVICES, len);    
  
  fm_default_readme_txt(nullptr, &len);    
  fm_dir_set_size(FM_README, len);    
  fm_dir_set_size(FM_SHEM, shem_gif_len);      
  
  // LOG: размер = длина синтезируемого CSV из кольцевого лога.    
  // log_ring_init() должен быть вызван до fm_init() (в setup()).    
  uint32_t llen = log_ring_synth_len();    
  if (llen > s_files[FM_LOG].max_size) llen = s_files[FM_LOG].max_size;    
  fm_dir_set_size(FM_LOG, llen);    
}    
  
// ----------------------------------------------------------------------------  
// MSC callbacks  
// ----------------------------------------------------------------------------  
static int32_t msc_read_cb(uint32_t lba, void* buffer, uint32_t bufsize) {    
  if (!buffer || bufsize < FM_SECTOR_SIZE || lba >= FM_SECTOR_COUNT) return -1;    
  rt.usb_connected = true;              // хост читает → сон запрещён    
  uint8_t* buf = (uint8_t*)buffer;    
  
  if (lba == 0) { memcpy(buf, s_boot, FM_SECTOR_SIZE); return FM_SECTOR_SIZE; }  
  if (lba <= FM_FAT_SECTORS) { fat_sector(lba, buf); return FM_SECTOR_SIZE; }  
  if (lba == FM_DIR_LBA) { memcpy(buf, s_dir, FM_SECTOR_SIZE); return FM_SECTOR_SIZE; }    
  if (lba > FM_DIR_LBA && lba < FM_DATA_START) {   // dir-сектора 1..4 — RPT_*    
    fm_rpt_dir_sector((uint8_t)(lba - FM_DIR_LBA), buf);    
    return FM_SECTOR_SIZE;    
  }    
  
  for (uint8_t f = 0; f < FM_COUNT; f++) {  
    if (lba < s_files[f].lba || lba >= s_files[f].lba + s_files[f].clusters)  
      continue;  
    uint32_t off = (lba - s_files[f].lba) * FM_SECTOR_SIZE;  
  
    if (f == FM_LOG) {    
      uint32_t llen = log_ring_synth_len();    
      if (off < llen) {    
        uint32_t n = llen - off;    
        if (n > FM_SECTOR_SIZE) n = FM_SECTOR_SIZE;    
        log_ring_synth(off, buf, n);    
        memset(buf + n, 0, FM_SECTOR_SIZE - n);    
      } else memset(buf, 0, FM_SECTOR_SIZE);    
    } else if (f == FM_README) {    
      uint32_t rlen; const uint8_t* r = fm_readme_data(&rlen);  
      if (off < rlen) {  
        uint32_t n = rlen - off;  
        if (n > FM_SECTOR_SIZE) n = FM_SECTOR_SIZE;  
        memcpy(buf, r + off, n);  
        memset(buf + n, 0, FM_SECTOR_SIZE - n);  
      } else memset(buf, 0, FM_SECTOR_SIZE);  
    } else if (f == FM_SHEM) {  
      if (off < shem_gif_len) {  
        uint32_t n = shem_gif_len - off;  
        if (n > FM_SECTOR_SIZE) n = FM_SECTOR_SIZE;  
        memcpy(buf, shem_gif + off, n);  
        memset(buf + n, 0, FM_SECTOR_SIZE - n);  
      } else memset(buf, 0, FM_SECTOR_SIZE);  
    } else {  
      memcpy(buf, file_data_ptr((FmFileId)f) + off, FM_SECTOR_SIZE);  
    }  
    return FM_SECTOR_SIZE;  
  }  
  // Отчёты: LBA → k-й отчёт, текст из flash-окна (заголовок 32 Б + текст)    
  if (lba >= FM_RPT_LBA && lba < FM_RPT_LBA + FM_RPT_CLUSTERS) {  
    uint32_t rel = lba - FM_RPT_LBA;  
    uint8_t  k   = (uint8_t)(rel / 8);          // номер отчёта  
    uint32_t off = (rel % 8) * FM_SECTOR_SIZE;  // смещение внутри текста  
    char name[12]; uint32_t epoch, len; const uint8_t* text;  
    if (report_store_get(k, name, &epoch, &text, &len) && off < len) {  
      uint32_t n = len - off;  
      if (n > FM_SECTOR_SIZE) n = FM_SECTOR_SIZE;  
      memcpy(buf, text + off, n);  
      memset(buf + n, 0, FM_SECTOR_SIZE - n);  
    } else memset(buf, 0, FM_SECTOR_SIZE);  
    return FM_SECTOR_SIZE;  
  }  
  memset(buf, 0, FM_SECTOR_SIZE);         // свободный пул / зазоры    
  return FM_SECTOR_SIZE;    
}    
  
static int32_t msc_write_cb(uint32_t lba, uint8_t* buffer, uint32_t bufsize) {    
  if (!buffer || bufsize < FM_SECTOR_SIZE || lba >= FM_SECTOR_COUNT) return -1;    
  rt.usb_connected = true;              // хост пишет → сон запрещён    
  
  // FAT (1..80) — read-only: наша FAT синтезируется, хостскую проглатываем  
  // с OK (отказ провоцирует ретраи и remount).  
  if (lba >= 1 && lba <= FM_FAT_SECTORS) return FM_SECTOR_SIZE;  
  
  // Каталог — принять, но метаданные наших файлов (кластер+размер, байты 26..31)  
  // восстановить из авторитетных значений: хост пишет dir по своему кэшу,  
  // чужой размер ломает соответствие с синтезируемой FAT → chkdsk "bad size".  
  if (lba > FM_DIR_LBA && lba < FM_DATA_START)    
    return FM_SECTOR_SIZE;                // dir-сектора RPT — read-only, проглотить    
  if (lba == FM_DIR_LBA) {      
    uint8_t saved[FM_COUNT][6];    
    for (uint8_t f = 0; f < FM_COUNT; f++)  
      memcpy(saved[f], &s_dir[f * 32 + 26], 6);  
  
    memcpy(s_dir, buffer, FM_SECTOR_SIZE);    
  
    for (uint8_t i = 0; i < 16; i++) {    
      uint8_t* e = &s_dir[i * 32];    
      if (e[0] == 0x00 || e[0] == 0xE5) continue;    
      int8_t known = -1;    
      for (uint8_t f = 0; f < FM_COUNT; f++)    
        if (!memcmp(e, s_files[f].name83, 11)) { known = (int8_t)f; break; }    
      if (known >= 0) {    
        memcpy(e + 26, saved[known], 2);              // кластер — всегда наш    
        if (known == FM_SET || known == FM_TX) {    
          // Размер от хоста — он редактор; обрезать по резерву кластеров    
          uint32_t hsz;    
          memcpy(&hsz, e + 28, 4);    
          if (hsz > s_files[known].max_size) {    
            hsz = s_files[known].max_size;    
            memcpy(e + 28, &hsz, 4);    
          }    
        } else {    
          memcpy(e + 28, saved[known] + 2, 4);        // размер — наш (LOG/README/…)    
        }    
        continue;    
      }    
      e[0] = 0xE5;                                    // чужая запись    
      // LFN-сироты перед ней (attr 0x0F) — иначе chkdsk "повреждённый    
      // длинный элемент папки" (как dir_fix_foreign в af_fm.cpp)    
      for (int k = (int)i - 1; k >= 0; k--) {    
        uint8_t* l = &s_dir[k * 32];    
        if (l[0] == 0x00 || l[0] == 0xE5 || l[11] != 0x0F) break;    
        l[0] = 0xE5;    
      }    
    }      
    // Хвост сектора 0 (записи 6..15): хост мог занулить → вернуть 0xE5,    
    // иначе 0x00 = конец каталога и RPT_* в секторах 1..4 невидимы    
    for (uint8_t i = FM_COUNT; i < 16; i++)    
      if (s_dir[i * 32] == 0x00) s_dir[i * 32] = 0xE5;    
    return FM_SECTOR_SIZE;      
  }      
  
  // Данные: пишем только SET/TX/DEVICES; read-only и пул — проглотить с OK  
  for (uint8_t f = 0; f < FM_COUNT; f++) {  
    if (lba < s_files[f].lba || lba >= s_files[f].lba + s_files[f].clusters)  
      continue;  
    if (s_files[f].read_only) return FM_SECTOR_SIZE;  
    uint8_t* d = file_data_ptr((FmFileId)f);  
    memcpy(d + (lba - s_files[f].lba) * FM_SECTOR_SIZE, buffer, FM_SECTOR_SIZE);  
    last_msc_write_time = millis();    
    pc_written_regions |= (uint8_t)(1u << f);    
    if (f == FM_SET || f == FM_TX) {    
      pc_file_written = true;             // дебаунс → парсер + FREQ_CONFIG    
      rt.last_tx_stop_reason = TX_STOP_CONFIG;    
      if (rt.is_transmitting) beacon_set_state(ST_TX_STOP);    
    }    
    if (f == FM_DEVICES) flash_store_request(FREQ_DEVICES);    
    return FM_SECTOR_SIZE;    
  }  
  return FM_SECTOR_SIZE;                  // пул/зазоры — проглотить  
}  
  
static void msc_flush_cb(void) { }  
  
// ----------------------------------------------------------------------------  
// API  
// ----------------------------------------------------------------------------  
void fm_init() {  
  fm_build_boot();  
  fm_build_dir();  
  fm_load_files();          // SET/TX/DEVICES из flash, дефолты при отсутствии  
  // fm_set_ready() не нужен: fm_msc_register() ставит setUnitReady(true) до begin()    
}    
  
void fm_file_write(FmFileId id, const uint8_t* data, uint32_t len) {  
  if (s_files[id].read_only) return;      // LOG/README/SHEM — не пишем  
  uint8_t* d = file_data_ptr(id);  
  if (!d) return;  
  if (len > s_files[id].max_size) len = s_files[id].max_size;  
  memset(d, 0, s_files[id].clusters * FM_SECTOR_SIZE);  
  memcpy(d, data, len);  
  fm_dir_set_size(id, len);  
}  
  
// Рост LOG.TXT отслеживается в fm_update() — log_ring_append() пишет    
// в кольцо напрямую, без участия file_manager.    
  
const uint8_t* fm_file_data(FmFileId id) { return file_data_ptr(id); }  
uint32_t       fm_file_max_size(FmFileId id) { return s_files[id].max_size; }  
  
// Диагностика (cmd_fmtest): FAT в RAM нет — отдаём boot-сектор.  
const uint8_t* fm_disk_image()    { return s_boot; }  
uint32_t       fm_disk_image_len(){ return sizeof(s_boot); }  
  
void fm_set_ready(void) {    
  s_ready = true;    
  usb_msc.setUnitReady(true);    
}    
// ready теперь ставится в fm_msc_register() до begin() — отразить в флаге  
bool fm_is_ready(void) { return s_ready; }

void fm_request_reenum(void) { s_reenum_pending = true; }

// Таблица файлов и размеры — для FMTABLE, flash_store_commit, st_config_update    
const FmFile* fm_file_table()            { return s_files; }    
uint32_t      fm_file_size(FmFileId id) {    
  uint32_t sz;    
  memcpy(&sz, &s_dir[id * 32 + 28], 4);   // фактический размер из каталога    
  return sz;    
}    
    
// Регистрация MSC в TinyUSB-стеке (вызывать до TinyUSBDevice.begin())    
void fm_msc_register() {    
  usb_msc.setID("RP2040", "Climate Disk", "1.1");   // ревизия = кэш-ключ Windows  
  usb_msc.setCapacity(FM_SECTOR_COUNT, FM_SECTOR_SIZE);    
  usb_msc.setReadWriteCallback(msc_read_cb, msc_write_cb, msc_flush_cb);      
  usb_msc.setUnitReady(true);     // образ уже построен в fm_init() — LUN READY сразу    
  s_ready = true;                 // для fm_is_ready()/FMTEST    
  usb_msc.begin();        
}    
    
// Периодика из loop(): дебаунс записи хоста → парсер + FREQ_CONFIG      
void fm_update() {      
  // Размер LOG.TXT = длина синтеза кольца; изменился → обновить каталог          
  // и сообщить хосту medium-changed (он держит старый dir в кэше).        
  {      
    uint32_t llen = log_ring_synth_len();      
    if (llen > s_files[FM_LOG].max_size) llen = s_files[FM_LOG].max_size;      
    if (llen != fm_file_size(FM_LOG)) {      
      fm_dir_set_size(FM_LOG, llen);      
      s_media_changed = true;      
    }      
  }      
    
  // Отчёты: report_store пометил каталог устаревшим → medium-changed,    
  // хост перечитает dir-сектора и увидит новый/удалённый RPT_*.TXT    
  if (report_store_dirty()) {    
    report_store_clear_dirty();    
    s_media_changed = true;    
  }    
    
  // Смена размера LOG.TXT → medium-changed:    
  if (s_media_changed && !pc_file_written &&    
      (uint32_t)(millis() - last_msc_write_time) > 2000) {        
    s_media_changed = false;        
    usb_msc.setUnitReady(false);   // следующий TEST UNIT READY → NOT READY      
    delay(50);                     // дать хосту успеть опросить      
    usb_msc.setUnitReady(true);    // READY → sense "medium changed"      
  }      
    
  // Команда REENUM: полный detach/attach — сбрасывает кэш Windows,      
  // COM-порт падает на ~1 с. Та же защита от записи хоста.      
  if (s_reenum_pending && !pc_file_written &&        
      (uint32_t)(millis() - last_msc_write_time) > 2000) {        
    s_reenum_pending = false;        
    if (TinyUSBDevice.mounted()) {      
      TinyUSBDevice.detach();      
      delay(100);      
      TinyUSBDevice.attach();      
    }      
  }      
  
  if (!pc_file_written) return;      
  if ((uint32_t)(millis() - last_msc_write_time) < 1000) return;  // покой 1 с      
  pc_file_written = false;          
  cfg_parse_set(s_set, fm_file_size(FM_SET), &hw_cfg);          
  cfg_parse_tx (s_tx,  fm_file_size(FM_TX),  &tx_cfg);          
  flash_store_request(FREQ_CONFIG);          
  rt.config_pending = true;   // st_idle() → ST_CONFIG_UPDATE → st_config_update()  
                            // НЕ beacon_set_state() напрямую — иначе коммит  
                            // вырвет ST_TX_ACTIVE посреди посылки  
}    