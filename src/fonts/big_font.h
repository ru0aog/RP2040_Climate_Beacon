#pragma once
#include <stdint.h>

#define BIG_DIGITS_COUNT     10u
#define BIG_FONT_GLYPH_COUNT 161u

extern const uint8_t  kBigDigits16x24[BIG_DIGITS_COUNT][16][3];
extern const uint8_t  kBigFont[BIG_FONT_GLYPH_COUNT][16][3];
extern const uint16_t kBigFontCodepoints[BIG_FONT_GLYPH_COUNT];

