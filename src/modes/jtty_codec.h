#pragma once  
// ============================================================================  
// jtty_codec.h — кодек JTTY (перенос из JTTY_beacon, актуальная версия)  
// TEXT5-алфавит с русским регистром и пробелами, кадры по 59 символов,  
// CRC-12. Эталонные тесты — в SELF_TEST.  
// ============================================================================  
  
#include <Arduino.h>  
  
#define JTTY_NSYMS      59      // символов в кадре  
#define JTTY_NTONES     4       // 4-FSK  
#define JTTY_SYMBOL_US  32000   // 32 мс  
#define JTTY_STEP_MHZ   31250   // 31.25 Гц в миллигерцах  
#define JTTY_MAX_MSG    80      // макс. длина сообщения  
  
// Кадр JTTY — упакованные данные одного кадра  
struct JttyFrame {  
  uint8_t data[16];           // размер по оригинальному кодеку  
};  
  
struct JttyFrameList {  
  JttyFrame frames[4];        // до 4 кадров на сообщение  
  uint8_t   nframes;  
};  
  
// Упаковка текста в кадры. false — сообщение недопустимо.  
bool jtty_pack_message(const char* text, JttyFrameList* fl, uint8_t flags, int8_t snr);  
  
// FEC-кодирование кадра в последовательность индексов тонов [JTTY_NSYMS].  
void jtty_payload_to_tones(const JttyFrame* frame, uint8_t* itone);  
  
// Самотест: эталонные векторы (сообщение → атомы → биты → 59 тонов, CRC-12).  
// Вызывается из SELF_TEST. false — расхождение с эталоном.  
bool jtty_self_test();  
