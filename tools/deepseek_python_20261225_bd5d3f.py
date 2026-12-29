#!/usr/bin/env python3
"""
ttf2bitmap.py — TrueType/OpenType → 16×24 растровый шрифт (C++ массив).

Формат вывода (как в big_font_extended.cpp):
    kBigFont16x24[glyph][16 columns][3 pages]
    page0 = y 0..7, page1 = y 8..15, page2 = y 16..23
    bit0 страницы = верхний пиксель страницы

Установка:
    pip install Pillow

Примеры:
    python3 ttf2bitmap.py DejaVuSans.ttf -o kBigFont.cpp
    python3 ttf2bitmap.py MyFont.ttf --size 16 --baseline 16
    python3 ttf2bitmap.py MyFont.ttf --charset "АБВГДабвгд 0123"
    python3 ttf2bitmap.py MyFont.ttf --preview
"""

import argparse
import sys
from pathlib import Path

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError:
    print("Требуется Pillow: pip install Pillow", file=sys.stderr)
    sys.exit(1)

GLYPH_W = 16
GLYPH_H = 24

# Расширенный набор символов, как в big_font_extended.cpp
DEFAULT_CHARSET = (
    "0123456789-"
    "ABCDEFGHIJKLMNOPQRSTUVWXYZ"
    "abcdefghijklmnopqrstuvwxyz"
    "АБВГДЕЁЖЗИЙКЛМНОПРСТУФХЦЧШЩЪЫЬЭЮЯ"
    "абвгдеёжзийклмнопрстуфхцчшщъыьэюя"
    " !\"#$%&'()*+,-./:;<=>?@[\\]^_`{|}~"
)


def render_glyph(font, char, baseline_y, threshold=128):
    """Рендер одного символа в битмап GLYPH_W×GLYPH_H (0/1)."""
    img = Image.new("L", (GLYPH_W, GLYPH_H), 0)
    draw = ImageDraw.Draw(img)
    try:
        # 'ms' = middle horizontal, baseline vertical
        draw.text((GLYPH_W // 2, baseline_y), char,
                  fill=255, font=font, anchor="ms")
    except Exception:
        draw.text((0, baseline_y), char, fill=255, font=font)

    bm = [[0] * GLYPH_W for _ in range(GLYPH_H)]
    px = img.load()
    for y in range(GLYPH_H):
        for x in range(GLYPH_W):
            if px[x, y] >= threshold:
                bm[y][x] = 1
    return bm


def bm_to_bytes(bm):
    """bm[y][x] → [[b0,b1,b2] × 16] в формате GDDRAM."""
    cols = []
    for x in range(GLYPH_W):
        pages = [0, 0, 0]
        for y in range(GLYPH_H):
            if bm[y][x]:
                pages[y // 8] |= (1 << (y % 8))
        cols.append(pages)
    return cols


def glyph_comment(char):
    cp = ord(char)
    if char == " ":
        return "U+0020 SPACE"
    if 0x20 <= cp <= 0x7E:
        return f"U+{cp:04X} {char}"
    return f"U+{cp:04X}"


def c_escape(s):
    return s.replace("\\", "\\\\").replace("\n", " ").replace("\r", "")


def write_cpp(glyphs, codepoints, out_path, source_name, size, baseline):
    lines = [
        "// ---------------------------------------------------------------------------",
        f"// Шрифт 16x24: сгенерировано из {source_name}",
        f"// size={size}px  baseline={baseline}px  matrix=16x24",
        "// Формат как у GDDRAM: page0 = верхние 8 px, бит0 = верхний пиксель.",
        "// kBigFont16x24Codepoints содержит Unicode-код символа для каждого глифа.",
        "// ---------------------------------------------------------------------------",
        "#include <Wire.h>",
        "#include <stdint.h>",
        "",
        f"#define BIG_FONT_GLYPH_COUNT {len(glyphs)}",
        "",
        f"extern const uint8_t kBigFont16x24[BIG_FONT_GLYPH_COUNT][16][3] = {{",
        "",
    ]

    for comment, g in glyphs:
        lines.append(f"    {{ // {c_escape(comment)}")
        for i in range(0, GLYPH_W, 4):
            part = g[i:i + 4]
            lines.append(
                "        " +
                ", ".join(f"{{0x{a:02X},0x{b:02X},0x{c:02X}}}"
                          for a, b, c in part) +
                ","
            )
        lines.append("    },")
        lines.append("")

    lines.append("};")
    lines.append("")
    lines.append("extern const uint16_t kBigFont16x24Codepoints[BIG_FONT_GLYPH_COUNT] = {")
    for i in range(0, len(codepoints), 8):
        chunk = codepoints[i:i + 8]
        lines.append("    " + ", ".join(f"0x{cp:04X}" for cp in chunk) + ",")
    lines.append("};")
    lines.append("")

    out_path.write_text("\n".join(lines), encoding="utf-8")


def preview_ascii(chars, bitmaps):
    """Показать ASCII-превью в консоли (для проверки)."""
    for ch, bm in zip(chars, bitmaps):
        print(f"\n=== {ch!r}  U+{ord(ch):04X} ===")
        for row in bm:
            print("".join("#" if v else "." for v in row))


def main():
    ap = argparse.ArgumentParser(
        description="TrueType/OpenType → 16×24 растровый шрифт (C++ массив)")
    ap.add_argument("ttf", help="Путь к .ttf или .otf")
    ap.add_argument("-o", "--output", default="font_bitmap.cpp",
                    help="Выходной .cpp файл (default: font_bitmap.cpp)")
    ap.add_argument("--size", type=int, default=16,
                    help="Размер шрифта в пикселях (default: 16)")
    ap.add_argument("--baseline", type=int, default=16,
                    help="Позиция baseline по Y в 24px ячейке (default: 16)")
    ap.add_argument("--charset", default=None,
                    help="Строка символов (default: Latin+Cyrillic+digits+punct)")
    ap.add_argument("--threshold", type=int, default=128,
                    help="Порог бинаризации 0..255 (default: 128)")
    ap.add_argument("--preview", action="store_true",
                    help="Показать ASCII-превью в консоли")
    args = ap.parse_args()

    font_path = Path(args.ttf)
    if not font_path.is_file():
        print(f"Файл не найден: {font_path}", file=sys.stderr)
        sys.exit(1)

    # Порядок символов без дублей
    raw = args.charset if args.charset else DEFAULT_CHARSET
    seen, chars = set(), []
    for c in raw:
        if c not in seen:
            seen.add(c)
            chars.append(c)

    font = ImageFont.truetype(str(font_path), size=args.size)

    # Проверка вертикального размещения
    ascent, descent = font.getmetrics()
    total = ascent + descent
    if total > GLYPH_H:
        print(f"WARN: ascent+descent = {total} > {GLYPH_H}, "
              f"уменьшите --size или сдвиньте --baseline", file=sys.stderr)
    if ascent > args.baseline:
        print(f"WARN: ascent={ascent} > baseline={args.baseline}, "
              f"верхушки могут обрезаться", file=sys.stderr)

    glyphs = []
    codepoints = []
    bitmaps = []
    for ch in chars:
        try:
            bm = render_glyph(font, ch, args.baseline, args.threshold)
        except Exception as e:
            print(f"WARN: {ch!r} (U+{ord(ch):04X}): {e}", file=sys.stderr)
            bm = [[0] * GLYPH_W for _ in range(GLYPH_H)]
        glyphs.append((glyph_comment(ch), bm_to_bytes(bm)))
        codepoints.append(ord(ch))
        bitmaps.append(bm)

    write_cpp(glyphs, codepoints, Path(args.output),
              font_path.name, args.size, args.baseline)

    if args.preview:
        preview_ascii(chars, bitmaps)

    print(f"\nOK: {args.output}")
    print(f"  глифов:        {len(glyphs)}")
    print(f"  шрифт:         {font_path.name}")
    print(f"  size:          {args.size}px")
    print(f"  baseline:      {args.baseline}px")
    print(f"  ascent/descent:{ascent}/{descent}")
    print(f"  charset:       {len(chars)} символов")


if __name__ == "__main__":
    main()