// ============================================================================
// src/disp/disp.cpp — реализация менеджера дисплея и диспетчера сообщений
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "disp.h"  
#include "disp_iface.h"  
#include "../board_init.h"        // device_DL  
#include "../beacon_state.h"      // rt — статус-строка  
#include "../vfo/vfo_iface.h"     // VFO_BACKEND_*  
  
extern uint8_t device_DL[5];      // [0]=found [1]=wire_no [2]=SDA [3]=SCL [4]=addr  
  
static const DispEngine* s_eng = nullptr;  
  
// ----------------------------------------------------------------------------  
// Выбор драйвера по адресу из device_DL  
// ----------------------------------------------------------------------------  
void disp_init(void) {  
  s_eng = nullptr;  
  if (device_DL[0] != 1) return;                    // дисплей не найден сканером  
  
  const uint8_t addr = device_DL[4];  
  if      (addr == 0x3C || addr == 0x3D) s_eng = disp_engine_oled();  
  else if (addr == 0x27 || addr == 0x3F) s_eng = disp_engine_lcd();  
  if (!s_eng) return;                               // адрес есть, драйвера нет  
  
  if (!s_eng->init(device_DL[1], device_DL[2], device_DL[3], addr)) {  
    s_eng = nullptr;  
    return;  
  }  
  Serial.printf("[DISP] display @0x%02X on wire%u SDA=%u SCL=%u (%ux%u)\n",  
                addr, device_DL[1], device_DL[2], device_DL[3],  
                s_eng->cols, s_eng->rows);  
}  
  
void disp_poll(void) { if (s_eng && s_eng->poll) s_eng->poll(); }  
  
void disp_putc(char c)                    { if (s_eng) s_eng->putc(c); }  
void disp_put_cp(uint16_t cp) {
  if (!s_eng || cp == 0) return;
  if (cp < 0x80) {
    s_eng->putc((char)cp);
  } else if (cp < 0x800) {
    s_eng->putc((char)(0xC0u | (cp >> 6)));
    s_eng->putc((char)(0x80u | (cp & 0x3Fu)));
  }
}
void disp_text(uint8_t r, const char* s)  { if (s_eng) s_eng->text(r, s); }  
void disp_status(const char* s)           { if (s_eng) s_eng->status(s); }  
void disp_clear(void)                     { if (s_eng) s_eng->clear(); }  
bool disp_present(void)                   { return s_eng && s_eng->present(); }  
uint8_t disp_rows(void)                   { return s_eng ? s_eng->rows : 0; }  
uint8_t disp_cols(void)                   { return s_eng ? s_eng->cols : 0; }  
  
// ----------------------------------------------------------------------------  
// Диспетчер сообщений: Serial + дисплей  
// ----------------------------------------------------------------------------  

void msg_print(const char* s) {  
  Serial.print(s);  
  if (!s_eng) return;  
  for (; *s; s++) if (*s != '\r') s_eng->putc(*s);  
  s_eng->putc('\n');  
}  
  
void msg_printf(const char* fmt, ...) {  
  char buf[128];  
  va_list ap;  
  va_start(ap, fmt);  
  vsnprintf(buf, sizeof(buf), fmt, ap);  
  va_end(ap);  
  msg_print(buf);  
}  
  
void msg_status(const char* s) {  
  Serial.println(s);  
  disp_status(s);  
}
