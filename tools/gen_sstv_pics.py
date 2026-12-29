import os
from PIL import Image

TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR  = os.path.dirname(TOOLS_DIR)

FILES = [
    ("tower", os.path.join(TOOLS_DIR, "PIC_01.BMP")),
    ("sat",   os.path.join(TOOLS_DIR, "PIC_02.BMP")),
    ("yagi",  os.path.join(TOOLS_DIR, "PIC_03.BMP")),
]

OUT_H   = os.path.join(ROOT_DIR, "src", "modes", "sstv_pics.h")
OUT_CPP = os.path.join(ROOT_DIR, "src", "modes", "sstv_pics.cpp")

def encode_pic(path):
    im = Image.open(path).convert("RGB").resize((320, 256), Image.Resampling.NEAREST)
    q = im.quantize(colors=256, method=Image.Quantize.MEDIANCUT)
    pal_raw = q.getpalette()[:256 * 3]
    pal = [(pal_raw[i*3], pal_raw[i*3+1], pal_raw[i*3+2]) for i in range(len(pal_raw)//3)]
    while len(pal) < 256:
        pal.append((0, 0, 0))
    idx_bytes = list(q.tobytes())
    rle = bytearray()
    row_offsets = []
    for y in range(256):
        row_offsets.append(len(rle))
        row = idx_bytes[y*320 : (y+1)*320]
        x = 0
        while x < 320:
            c = row[x]
            run = 1
            while x + run < 320 and row[x + run] == c and run < 255:
                run += 1
            rle.extend((run, c))
            x += run
    return pal, row_offsets, rle

with open(OUT_H, "w", encoding="utf-8") as fh:
    fh.write("""#pragma once
#include <stdint.h>

// Встроенные картинки SSTV во Flash (0 = авто/PIC.BMP, 1 = Вышка, 2 = Спутник, 3 = Яги)
#define SSTV_BUILTIN_COUNT 3u

void sstv_builtin_render_row(uint8_t pic_id, uint16_t src_y, uint8_t* out_rgb);
""")

with open(OUT_CPP, "w", encoding="utf-8") as fc:
    fc.write('#include "sstv_pics.h"\n\n')
    for idx, (name, path) in enumerate(FILES, 1):
        pal, offs, rle = encode_pic(path)
        print(f"[{idx}] {name} ({os.path.basename(path)}): {len(rle)} bytes RLE")
        fc.write(f"static const uint8_t kPal_{idx}[256][3] = {{\n")
        for r, g, b in pal:
            fc.write(f"  {{{r},{g},{b}}},")
        fc.write("\n};\n")
        fc.write(f"static const uint32_t kOff_{idx}[256] = {{\n  ")
        fc.write(",".join(str(o) for o in offs))
        fc.write("\n};\n")
        fc.write(f"static const uint8_t kRle_{idx}[{len(rle)}] = {{\n  ")
        fc.write(",".join(str(b) for b in rle))
        fc.write("\n};\n\n")

    fc.write("""void sstv_builtin_render_row(uint8_t pic_id, uint16_t src_y, uint8_t* out_rgb) {
  if (src_y >= 256u) src_y = 255u;
  const uint8_t (*pal)[3] = (pic_id == 2u) ? kPal_2 : (pic_id == 3u) ? kPal_3 : kPal_1;
  const uint32_t* offs    = (pic_id == 2u) ? kOff_2 : (pic_id == 3u) ? kOff_3 : kOff_1;
  const uint8_t*  rle     = (pic_id == 2u) ? kRle_2 : (pic_id == 3u) ? kRle_3 : kRle_1;
  const uint8_t*  p       = rle + offs[src_y];
  uint16_t x = 0;
  while (x < 320u) {
    uint8_t run = *p++;
    uint8_t ci  = *p++;
    uint8_t r = pal[ci][0], g = pal[ci][1], b = pal[ci][2];
    for (uint8_t k = 0; k < run && x < 320u; k++, x++) {
      out_rgb[x * 3 + 0] = r;
      out_rgb[x * 3 + 1] = g;
      out_rgb[x * 3 + 2] = b;
    }
  }
}
""")
print("Done! Generated src/modes/sstv_pics.h and src/modes/sstv_pics.cpp")
