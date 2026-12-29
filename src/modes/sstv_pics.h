#pragma once
#include <stdint.h>

// Встроенные картинки SSTV во Flash (0 = авто/PIC.BMP, 1 = Вышка, 2 = Спутник, 3 = Яги)
#define SSTV_BUILTIN_COUNT 3u

void sstv_builtin_render_row(uint8_t pic_id, uint16_t src_y, uint8_t* out_rgb);
