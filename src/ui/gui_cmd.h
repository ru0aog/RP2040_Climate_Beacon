// ============================================================================  
// src/ui/gui_cmd.h — машинные команды для GUI-панели  
// ============================================================================  
#pragma once  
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



