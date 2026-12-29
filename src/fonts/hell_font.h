#pragma once
#include <stdint.h>

#define HELL_FONT_ROWS 14u
#define HELL_FONT_COLS 7u

struct hell_glyph_t {
  uint16_t ch;
  uint16_t row[HELL_FONT_ROWS];
};

const hell_glyph_t* hell_font_lookup(uint16_t cp);
