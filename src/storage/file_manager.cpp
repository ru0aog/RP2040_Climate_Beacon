// ============================================================================
// src/storage/file_manager.cpp — реализация виртуальной ФС FAT16 и MSC-колбэков
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// 
//   LBA 0        boot  
//   LBA 1..80    FAT (80 секторов — синтез)  
//   LBA 81       root dir (1 сектор, 16 записей: 6 файлов + запас)      
//   LBA 82..97   SET.TXT      (16 кл = 8 КБ резерв)      
//   LBA 98..113  TX.TXT       (16 кл = 8 КБ)      
//   LBA 114..161 README.TXT   (48 кл = 24 КБ, rodata)      
//   LBA 162..417 SHEM.GIF     (256 кл = 128 КБ, rodata)      
//   LBA 418..421 DEVICES.TBL  (4 кл = 2 КБ)      
//   LBA 422..3493 LOG.TXT     (3072 кл = 1.5 МБ, синтез из кольца)      
//   LBA 3494..   свободный пул ~8.7 МБ (записи проглатываются) 
// ============================================================================  
  
#include "file_manager.h"
#include "flash_store.h"
#include "log_ring.h"
#include "report_store.h"
#include "../diagnostics.h"  
#include "../beacon_state.h"  
#include "config_parser.h"
#include "shem_gif.h"          // shem_gif[] / shem_gif_len  
#include "../modes/sstv_pics.h"
#include "../ui/gui_cmd.h"     // g_txt_work_buf (общий 4 КБ буфер)
#include <Adafruit_TinyUSB.h>  
  
static void fm_dir_set_size(FmFileId id, uint32_t size);    
static void fm_load_files();    
  
// ----------------------------------------------------------------------------  
// Геометрия FAT16  
// ----------------------------------------------------------------------------  
#define FM_DIR_SECTORS    1u                             // 16 записей: 7 файлов + запас    
#define FM_DIR_LBA        (1u + FM_FAT_SECTORS)          // 81      
#define FM_DATA_START     (FM_DIR_LBA + FM_DIR_SECTORS)  // 82
  
// Кластер = 1 сектор, нумерация с 2. Резервы под файлы:  
#define FM_SET_CLUSTERS     8u     // 4 КБ (соответствует лимиту слота Flash 4076 Б)  
#define FM_TX_CLUSTERS      8u     // 4 КБ  
#define FM_README_CLUSTERS  48u    // 24 КБ  
#define FM_GIF_CLUSTERS     256u   // 128 КБ — реальная схема ~103 КБ  
#define FM_DEVICES_CLUSTERS 4u     // 2 КБ  
#define FM_LOG_CLUSTERS     3072u  // 1.5 МБ — вся таблица при полном кольце  
#define FM_PIC_CLUSTERS     1872u  // 936 КБ (234 сектора Flash под BMP до 640x496x24)
  
#define FM_SET_LBA     FM_DATA_START                                   // 82  
#define FM_TX_LBA      (FM_SET_LBA + FM_SET_CLUSTERS)                  // 90  
#define FM_README_LBA  (FM_TX_LBA + FM_TX_CLUSTERS)                    // 98  
#define FM_GIF_LBA     (FM_README_LBA + FM_README_CLUSTERS)            // 146  
#define FM_DEVICES_LBA (FM_GIF_LBA + FM_GIF_CLUSTERS)                  // 402  
#define FM_LOG_LBA     (FM_DEVICES_LBA + FM_DEVICES_CLUSTERS)          // 406      
#define FM_PIC0_LBA    (FM_LOG_LBA + FM_LOG_CLUSTERS)                  // 3478
#define FM_RPT_SLOTS        (16u - FM_COUNT)               // 6 слотов в корневом каталоге (10..15)
#define FM_RPT_CLUSTERS     8u                             // 4 КБ на отчёт

#define FM_PIC1_LBA    (FM_PIC0_LBA + FM_PIC_CLUSTERS)                 // 5350
#define FM_PIC2_LBA    (FM_PIC1_LBA + 482u)                            // 5832 (241 КБ = 482 кл)
#define FM_PIC3_LBA    (FM_PIC2_LBA + 482u)                            // 6314
#define FM_RPT_LBA     (FM_PIC3_LBA + 482u)                            // 6796 (6 * 8 = 48 секторов)
#define FM_FREE_LBA    (FM_RPT_LBA + FM_RPT_SLOTS * FM_RPT_CLUSTERS)   // 6844
  
// Первые кластеры (нумерация с 2):  
#define CL_SET     2u  
#define CL_TX      (CL_SET + FM_SET_CLUSTERS)              // 10  
#define CL_README  (CL_TX + FM_TX_CLUSTERS)                // 18  
#define CL_GIF     (CL_README + FM_README_CLUSTERS)        // 66  
#define CL_DEVICES (CL_GIF + FM_GIF_CLUSTERS)              // 322  
#define CL_LOG     (CL_DEVICES + FM_DEVICES_CLUSTERS)      // 326
#define CL_PIC0    (CL_LOG + FM_LOG_CLUSTERS)              // 3398
#define CL_PIC1    (CL_PIC0 + FM_PIC_CLUSTERS)             // 5270
#define CL_PIC2    (CL_PIC1 + 482u)                        // 5752
#define CL_PIC3    (CL_PIC2 + 482u)                        // 6234
#define CL_RPT     (CL_PIC3 + 482u)                        // 6716
  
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
  { "PIC_00  BMP", CL_PIC0,    FM_PIC_CLUSTERS,     FM_PIC0_LBA,    FM_PIC_CLUSTERS*512u,     false },  
  { "PIC_01  BMP", CL_PIC1,    482u,                FM_PIC1_LBA,    FS_PIC_DEF_BMP_SZ,        true  },  
  { "PIC_02  BMP", CL_PIC2,    482u,                FM_PIC2_LBA,    FS_PIC_DEF_BMP_SZ,        true  },  
  { "PIC_03  BMP", CL_PIC3,    482u,                FM_PIC3_LBA,    FS_PIC_DEF_BMP_SZ,        true  },  
};  

// Двухбуферный конвейер записи PIC_01..03.BMP (msc_write_cb -> SRAM -> fm_update -> Flash)
static uint8_t           s_pic_buf[2][FS_SECTOR_SIZE];
static uint8_t           s_pic_w_idx     = 0;      // активный буфер приёма из USB (0 или 1)
static uint8_t           s_pic_cur_slot  = 0;
static int16_t           s_pic_cur_sec   = -1;
static uint8_t           s_pic_sub_mask  = 0;

static volatile bool     s_pic_pend_flag = false;  // второй буфер ждёт записи во Flash в fm_update()
static volatile uint8_t  s_pic_pend_idx  = 0;
static volatile uint8_t  s_pic_pend_slot = 0;
static volatile uint16_t s_pic_pend_sec  = 0;

static volatile uint32_t s_pic_pool_lba  = 0;
static volatile uint8_t  s_pic_pool_slot = 0;
static volatile uint32_t s_pic_last_ms   = 0;

bool fm_pic_busy(void) {
  return s_pic_pend_flag || (s_pic_cur_sec >= 0) ||
         (s_pic_last_ms != 0 && (uint32_t)(millis() - s_pic_last_ms) < 1500u);
}
  
// RAM: boot + dir + SET + TX + DEVICES (~19 КБ). FAT/README/SHEM/LOG — синтез.  
static uint8_t  s_boot[FM_SECTOR_SIZE];  
static uint8_t  s_dir[FM_SECTOR_SIZE];  
static uint8_t  s_set[FM_SET_CLUSTERS * FM_SECTOR_SIZE];
static uint8_t  s_tx[FM_TX_CLUSTERS * FM_SECTOR_SIZE];
static uint8_t  s_devices[FM_DEVICES_CLUSTERS * FM_SECTOR_SIZE];

// Shadow-буфер: atomic-save редакторы пишут temp-файл в свободный пул,
// а не в кластеры SET/TX. Копим записи пула сюда; при dir-записи, где
// SET/TX получает чужой стартовый кластер, переносим в буфер файла.
static uint8_t  s_shadow[FM_SET_CLUSTERS * FM_SECTOR_SIZE];
static bool     s_shadow_valid = false;
  
static Adafruit_USBD_MSC usb_msc;    
static bool     s_ready = false;    
static uint32_t s_vid = 0x20261216;   // bump: RPT удалены, dir 1 сектор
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
      return (n == cl + s_files[i].clusters - 1u) ? 0xFFFF : (uint16_t)(n + 1u);    
  }
  uint16_t rpt_end = CL_RPT + FM_RPT_SLOTS * FM_RPT_CLUSTERS;
  if (n >= CL_RPT && n < rpt_end) {
    uint16_t off = n - CL_RPT;
    return ((off % FM_RPT_CLUSTERS) == FM_RPT_CLUSTERS - 1u) ? 0xFFFF : (uint16_t)(n + 1u);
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
  b[17] = 16; b[18] = 0;                  // root entries = 16 (1 сектор)
  const uint16_t ts16 = (uint16_t)FM_SECTOR_COUNT;   // 20480 < 65536  
  memcpy(&b[19], &ts16, 2);  
  b[21] = 0xF8;                           // media  
  const uint16_t fat_sz = (uint16_t)FM_FAT_SECTORS;  
  memcpy(&b[22], &fat_sz, 2);             // sectors/FAT = 80  
  b[24] = 1;  b[25] = 0;                  // spt  
  b[26] = 1;  b[27] = 0;                  // heads  
  b[36] = 0x80; b[38] = 0x29;  
  memcpy(&b[39], &s_vid, 4);  
  memcpy(&b[43], "WXBEACON   ", 11);      // метка тома — 11 байт, без \0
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
  
void fm_refresh_reports(void) {
  uint8_t total = report_store_count();
  uint8_t show  = (total > FM_RPT_SLOTS) ? FM_RPT_SLOTS : total;
  uint8_t start = total - show; // показываем самые свежие отчёты
  for (uint8_t s = 0; s < FM_RPT_SLOTS; s++) {
    uint8_t* e = &s_dir[(FM_COUNT + s) * 32];
    if (s < show) {
      char raw_name[12];
      uint32_t ep = 0, rlen = 0;
      const uint8_t* txt = nullptr;
      if (report_store_get((uint8_t)(start + s), raw_name, &ep, &txt, &rlen) && txt && rlen > 0) {
        // Преобразуем "MM-DD_AA.TXT" (12 байт с точкой) в FAT16 8.3 ("MM-DD_AATXT")
        char fat83[12];
        memcpy(fat83, raw_name, 8);
        memcpy(fat83 + 8, raw_name + 9, 3);
        fat83[11] = 0;
        if (rlen > FM_RPT_CLUSTERS * FM_SECTOR_SIZE) rlen = FM_RPT_CLUSTERS * FM_SECTOR_SIZE;
        dir_entry(e, fat83, (uint16_t)(CL_RPT + s * FM_RPT_CLUSTERS), rlen);
        continue;
      }
    }
    memset(e, 0, 32);
    e[0] = 0xE5;
  }
}

static void fm_build_dir() {        
  memset(s_dir, 0, sizeof(s_dir));        
  for (uint8_t i = 0; i < FM_COUNT; i++) {
    dir_entry(&s_dir[i * 32], s_files[i].name83, s_files[i].first_cluster, 0);        
  }
  fm_refresh_reports();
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

// Синтез 512-байтного куска встроенного 24-битного BMP 320x256 из Flash (slot = 0..2 -> #1..#3)
static void fm_pic_synth_default(uint8_t slot, uint32_t off, uint8_t* dst, uint32_t len) {
  static const uint8_t kHdr[54] = {
    'B','M', 0x36,0xC0,0x03,0x00, 0,0,0,0, 54,0,0,0,
    40,0,0,0, 0x40,0x01,0,0, 0x00,0x01,0,0, 1,0, 24,0,
    0,0,0,0, 0x00,0xC0,0x03,0x00, 0x13,0x0B,0,0, 0x13,0x0B,0,0, 0,0,0,0, 0,0,0,0
  };
  static uint8_t  s_row_rgb[320 * 3];
  static uint8_t  s_cached_slot = 255;
  static uint16_t s_cached_y    = 65535;

  for (uint32_t i = 0; i < len; i++) {
    uint32_t p = off + i;
    if (p < 54u) {
      dst[i] = kHdr[p];
    } else if (p < FS_PIC_DEF_BMP_SZ) {
      uint32_t pix_off = p - 54u;
      uint16_t bmp_y   = (uint16_t)(pix_off / 960u);
      uint16_t src_y   = (uint16_t)(255u - bmp_y);
      if (s_cached_slot != slot || s_cached_y != src_y) {
        sstv_builtin_render_row((uint8_t)(slot + 1u), src_y, s_row_rgb);
        s_cached_slot = slot;
        s_cached_y    = src_y;
      }
      uint32_t x  = (pix_off % 960u) / 3u;
      uint32_t ch = pix_off % 3u; // BMP хранит BGR (2 - ch)
      dst[i] = s_row_rgb[x * 3u + (2u - ch)];
    } else {
      dst[i] = 0;
    }
  }
}

static void fm_pic_commit_pending(void) {
  if (!s_pic_pend_flag) return;
  flash_pic_write_sector(s_pic_pend_slot, s_pic_pend_sec, s_pic_buf[s_pic_pend_idx]);
  s_pic_pend_flag = false;
}

static bool fm_pic_push_active_to_pending(void) {
  if (s_pic_cur_sec < 0 || s_pic_sub_mask == 0) return true;
  if (s_pic_pend_flag) return false; // второй буфер ещё прожигается — просим USB подождать
  s_pic_pend_idx  = s_pic_w_idx;
  s_pic_pend_slot = s_pic_cur_slot;
  s_pic_pend_sec  = (uint16_t)s_pic_cur_sec;
  s_pic_pend_flag = true;
  s_pic_w_idx    ^= 1u;
  s_pic_cur_sec   = -1;
  s_pic_sub_mask  = 0;
  return true;
}

// Возвращает false, если оба буфера заняты (msc_write_cb вернёт 0 -> USB flow control)
static bool fm_pic_stage_512(uint8_t slot, uint32_t file_off, const uint8_t* sec512) {
  if (slot >= flash_pic_slot_count() || file_off >= FS_PIC_SLOT_LEN) return true;
  uint16_t sec4k = (uint16_t)(file_off / FS_SECTOR_SIZE);
  uint8_t  sub   = (uint8_t)((file_off % FS_SECTOR_SIZE) / FM_SECTOR_SIZE);
  if (s_pic_cur_slot != slot || s_pic_cur_sec != (int16_t)sec4k) {
    if (!fm_pic_push_active_to_pending()) return false;
    memcpy(s_pic_buf[s_pic_w_idx], flash_pic_xip_ptr(slot) + (uint32_t)sec4k * FS_SECTOR_SIZE, FS_SECTOR_SIZE);
    s_pic_cur_slot = slot;
    s_pic_cur_sec  = (int16_t)sec4k;
    s_pic_sub_mask = 0;
  }
  uint8_t next_mask = (uint8_t)(s_pic_sub_mask | (1u << sub));
  if (next_mask == 0xFFu && s_pic_pend_flag) {
    return false; // предыдущий сектор ещё прожигается во Flash — просим USB подождать
  }
  memcpy(s_pic_buf[s_pic_w_idx] + (uint32_t)sub * FM_SECTOR_SIZE, sec512, FM_SECTOR_SIZE);
  s_pic_sub_mask = next_mask;
  s_pic_last_ms  = millis();
  if (s_pic_sub_mask == 0xFFu) {
    fm_pic_push_active_to_pending();
  }
  return true;
}

// Загрузка файлов: сначала flash (FOBJ_*), при отсутствии валидного слота —  
// дефолты. Без этого конфиг писался во flash, но никогда не читался обратно:  
// после ребута SET/TX/DEVICES всегда были дефолтными (BUG-002).  
static void fm_load_files() {    
  uint32_t len;      

  cfg_defaults(&hw_cfg, &tx_cfg);     // ДО парсинга: поля без тегов = дефолт, не нули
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
  fm_refresh_pic_sizes();
  fm_dir_set_size(FM_PIC1, FS_PIC_DEF_BMP_SZ);
  fm_dir_set_size(FM_PIC2, FS_PIC_DEF_BMP_SZ);
  fm_dir_set_size(FM_PIC3, FS_PIC_DEF_BMP_SZ);
  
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
    } else if (f == FM_PIC0) {
      uint32_t psz = FS_PIC_DEF_BMP_SZ;
      bool valid = flash_pic_get_info(0, nullptr, nullptr, &psz);
      if (off < psz) {
        uint32_t n = psz - off;
        if (n > FM_SECTOR_SIZE) n = FM_SECTOR_SIZE;
        if (valid) memcpy(buf, flash_pic_xip_ptr(0) + off, n);
        else fm_pic_synth_default(0, off, buf, n);
        memset(buf + n, 0, FM_SECTOR_SIZE - n);
      } else memset(buf, 0, FM_SECTOR_SIZE);
    } else if (f >= FM_PIC1 && f <= FM_PIC3) {
      uint8_t b_slot = (uint8_t)(f - FM_PIC1);
      if (off < FS_PIC_DEF_BMP_SZ) {
        uint32_t n = FS_PIC_DEF_BMP_SZ - off;
        if (n > FM_SECTOR_SIZE) n = FM_SECTOR_SIZE;
        fm_pic_synth_default(b_slot, off, buf, n);
        memset(buf + n, 0, FM_SECTOR_SIZE - n);
      } else memset(buf, 0, FM_SECTOR_SIZE);
    }
    else {  
      memcpy(buf, file_data_ptr((FmFileId)f) + off, FM_SECTOR_SIZE);  
    }  
    return FM_SECTOR_SIZE;  
  }
  if (lba >= FM_RPT_LBA && lba < FM_FREE_LBA) {
    uint32_t rel = lba - FM_RPT_LBA;
    uint8_t  s   = (uint8_t)(rel / FM_RPT_CLUSTERS);
    uint32_t off = (rel % FM_RPT_CLUSTERS) * FM_SECTOR_SIZE;
    uint8_t total = report_store_count();
    uint8_t show  = (total > FM_RPT_SLOTS) ? FM_RPT_SLOTS : total;
    uint8_t start = total - show;
    char raw_name[12];
    uint32_t ep = 0, rlen = 0;
    const uint8_t* txt = nullptr;
    if (s < show && report_store_get((uint8_t)(start + s), raw_name, &ep, &txt, &rlen) && txt && off < rlen) {
      uint32_t n = rlen - off;
      if (n > FM_SECTOR_SIZE) n = FM_SECTOR_SIZE;
      memcpy(buf, txt + off, n);
      memset(buf + n, 0, FM_SECTOR_SIZE - n);
    } else {
      memset(buf, 0, FM_SECTOR_SIZE);
    }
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
        uint16_t hcl;  
        memcpy(&hcl, e + 26, 2);                      // кластер от хоста (до подмены)  
        memcpy(e + 26, saved[known], 2);              // кластер — всегда наш      
        if (known == FM_SET || known == FM_TX) {      
          // Размер от хоста — он редактор; обрезать по резерву кластеров      
          uint32_t hsz;      
          memcpy(&hsz, e + 28, 4);      
          if (hsz > s_files[known].max_size) {      
            hsz = s_files[known].max_size;      
            memcpy(e + 28, &hsz, 4);      
          }  
          // Atomic-save: хост отдал файлу кластер из пула → данные лежат  
          // в shadow, а не в s_set/s_tx. Переносим и штатно триггерим парсер.  
          if (hcl != s_files[known].first_cluster && s_shadow_valid) {  
            uint8_t* d = file_data_ptr((FmFileId)known);  
            uint32_t n = (hsz < sizeof(s_shadow)) ? hsz : sizeof(s_shadow);  
            memset(d, 0, s_files[known].clusters * FM_SECTOR_SIZE);  
            memcpy(d, s_shadow, n);  
            s_shadow_valid = false;  
            last_msc_write_time = millis();  
            pc_written_regions |= (uint8_t)(1u << known);  
            pc_file_written = true;  
            rt.last_tx_stop_reason = TX_STOP_CONFIG;  
      if (rt.state == ST_TX_ACTIVE) beacon_set_state(ST_TX_STOP);
          }  
        } else if (known == FM_PIC0) {
          uint32_t hsz = 0;
          memcpy(&hsz, e + 28, 4);
          if (hsz > FS_PIC_SLOT_LEN) {
            hsz = FS_PIC_SLOT_LEN;
            memcpy(e + 28, &hsz, 4);
          }
          if (hcl >= 2u && hcl != s_files[known].first_cluster) {
            s_pic_pool_lba  = FM_DATA_START + ((uint32_t)hcl - 2u);
            s_pic_pool_slot = 0;
          }
        }
        else {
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
    // Восстанавливаем слоты отчётов (записи 10..15)
    fm_refresh_reports();
    return FM_SECTOR_SIZE;      
  }      
  
  // Данные: пишем SET/TX/DEVICES/PIC; read-only — проглотить с OK  
  for (uint8_t f = 0; f < FM_COUNT; f++) {  
    if (lba < s_files[f].lba || lba >= s_files[f].lba + s_files[f].clusters)  
      continue;  
    if (s_files[f].read_only) return FM_SECTOR_SIZE;  
    if (f == FM_PIC0) {
      return fm_pic_stage_512(0, (lba - s_files[f].lba) * FM_SECTOR_SIZE, buffer)
             ? (int32_t)FM_SECTOR_SIZE : 0;
    }
    uint8_t* d = file_data_ptr((FmFileId)f);  
    memcpy(d + (lba - s_files[f].lba) * FM_SECTOR_SIZE, buffer, FM_SECTOR_SIZE);  
    last_msc_write_time = millis();    
    pc_written_regions |= (uint8_t)(1u << f);    
    if (f == FM_SET || f == FM_TX) {    
      pc_file_written = true;             // дебаунс → парсер + FREQ_CONFIG    
      rt.last_tx_stop_reason = TX_STOP_CONFIG;    
      if (rt.state == ST_TX_ACTIVE) beacon_set_state(ST_TX_STOP);
    }    
    if (f == FM_DEVICES) flash_store_request(FREQ_DEVICES);    
    return FM_SECTOR_SIZE;    
  }  
  // Свободный пул: если Windows начала писать новый BMP в пул ДО обновления каталога —
  // сразу фиксируем базовый LBA по заголовку "BM" и пишем потоково без потери начала!
  if (lba >= FM_FREE_LBA) {  
    if (buffer[0] == 'B' && buffer[1] == 'M' &&
        (s_pic_pool_lba == 0 || lba < s_pic_pool_lba || lba >= s_pic_pool_lba + FM_PIC_CLUSTERS)) {
      if (!fm_pic_push_active_to_pending()) return 0;
      s_pic_pool_lba = lba;
      if (s_pic_pool_slot >= flash_pic_slot_count()) s_pic_pool_slot = 0;
    }
    if (s_pic_pool_lba != 0 && lba >= s_pic_pool_lba && lba < s_pic_pool_lba + FM_PIC_CLUSTERS) {
      return fm_pic_stage_512(s_pic_pool_slot, (lba - s_pic_pool_lba) * FM_SECTOR_SIZE, buffer)
             ? (int32_t)FM_SECTOR_SIZE : 0;
    }
    uint32_t off = (lba - FM_FREE_LBA) * FM_SECTOR_SIZE;  
    if (off < sizeof(s_shadow)) {  
      memcpy(s_shadow + off, buffer, FM_SECTOR_SIZE);  
      s_shadow_valid = true;  
    }  
  }  
  return FM_SECTOR_SIZE;                  // зазоры — проглотить    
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
  usb_msc.setID("RP2040", "Beacon Disk", "1.1");   // ревизия = кэш-ключ Windows  
  usb_msc.setCapacity(FM_SECTOR_COUNT, FM_SECTOR_SIZE);    
  usb_msc.setReadWriteCallback(msc_read_cb, msc_write_cb, msc_flush_cb);      
  usb_msc.setUnitReady(true);     // образ уже построен в fm_init() — LUN READY сразу    
  s_ready = true;                 // для fm_is_ready()/FMTEST    
  usb_msc.begin();        
}    
    
// Периодика из loop(): дебаунс записи хоста → парсер + FREQ_CONFIG      
void fm_update() {      
  // Обновление размера LOG.TXT в каталоге отключено, чтобы Windows не перечитывала диск
  /*
  {      
    uint32_t llen = log_ring_synth_len();      
    if (llen > s_files[FM_LOG].max_size) llen = s_files[FM_LOG].max_size;      
    if (llen != fm_file_size(FM_LOG)) {      
      fm_dir_set_size(FM_LOG, llen);      
      s_media_changed = true;      
    }      
  }      
  */
  
  /*
  // ОТКЛЮЧЕНО: переэнумерация при записи в лог убрана — новые записи  
  // видны хосту только после перезагрузки платы.

  // Смена размера LOG.TXT → medium-changed:    
  if (s_media_changed && !pc_file_written &&    
      (uint32_t)(millis() - last_msc_write_time) > 2000) {        
    s_media_changed = false;        
    usb_msc.setUnitReady(false);   // следующий TEST UNIT READY → NOT READY      
    delay(50);                     // дать хосту успеть опросить      
    usb_msc.setUnitReady(true);    // READY → sense "medium changed"      
  }      
*/

  // Команда REENUM: полный detach/attach — сбрасывает кэш Windows,      
  // COM-порт падает на ~1 с. Та же защита от записи хоста.      
  fm_pic_commit_pending();
  if (s_pic_cur_sec >= 0 && !s_pic_pend_flag && (uint32_t)(millis() - s_pic_last_ms) > 400) {
    fm_pic_push_active_to_pending();
    fm_pic_commit_pending();
  }
  if (s_pic_pool_lba != 0 && !s_pic_pend_flag && s_pic_cur_sec < 0 &&
      (uint32_t)(millis() - s_pic_last_ms) > 2500) {
    s_pic_pool_lba = 0;
  }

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
  cfg_defaults(&hw_cfg, &tx_cfg);     // сброс к дефолтам перед парсингом — 
                                      // удалённые из SET.TXT теги не должны  
                                      // оставлять старые значения
  cfg_parse_set(s_set, fm_file_size(FM_SET), &hw_cfg);          
  cfg_parse_tx (s_tx,  fm_file_size(FM_TX),  &tx_cfg);          
  flash_store_request(FREQ_CONFIG);          
  rt.config_pending = true;   // st_idle() → ST_CONFIG_UPDATE → st_config_update().  
                            // Если запись пришла во время TX — write_cb уже  
                            // вызвал beacon_set_state(ST_TX_STOP): посылка  
                            // прерывается (TX_ABORT/TX_STOP_CONFIG), коммит  
                            // выполняется после возврата автомата в idle.
}

// Идёт приём файла от хоста: записи были, дебаунс 1 с ещё не вышел.  
// st_idle() использует как гейт рестарта TX — иначе прерванная записью  
// посылка перезапустится со СТАРЫМИ параметрами до применения конфига.  
bool fm_save_inflight(void) {  
  return pc_file_written;  
}

void fm_refresh_pic_sizes(void) {
  uint32_t psz = FS_PIC_DEF_BMP_SZ;
  flash_pic_get_info(0, nullptr, nullptr, &psz);
  fm_dir_set_size(FM_PIC0, psz);
}

void fm_pic_read_builtin(uint8_t builtin_idx, uint32_t off, uint8_t* dst, uint32_t len) {
  fm_pic_synth_default(builtin_idx, off, dst, len);
}

