#!/usr/bin/env python3
"""
ttf2bitmap_gui.py — GUI-конвертер TTF/OTF → растровый шрифт с настраиваемой сеткой.

Установка:
    pip install Pillow

Запуск:
    python3 ttf2bitmap_gui.py
"""

import sys, os, re
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from pathlib import Path

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError:
    msg = "Требуется библиотека Pillow:\npip install Pillow"
    if os.name == "nt":
        import ctypes
        ctypes.windll.user32.MessageBoxW(0, msg, "Ошибка запуска", 0x10)
    else:
        print(msg)
    raise SystemExit(1)

DEFAULT_W = 16
DEFAULT_H = 24

DEFAULT_CHARSET = (
    "0123456789-"
    "ABCDEFGHIJKLMNOPQRSTUVWXYZ"
    "abcdefghijklmnopqrstuvwxyz"
    "АБВГДЕЁЖЗИЙКЛМНОПРСТУФХЦЧШЩЪЫЬЭЮЯ"
    "абвгдеёжзийклмнопрстуфхцчшщъыьэюя"
    " !\"#$%&'()*+,-./:;<=>?@[\\]^_`{|}~"
)


# ---------------------------------------------------------------- core
def render_glyph(font, char, baseline_y, W, H, threshold=128, center_vert=False):
    """Рендер одного символа в битмап W×H (0/1)."""
    img = Image.new("L", (W, H), 0)

    if center_vert:
        big = Image.new("L", (W, H * 3), 0)
        d2 = ImageDraw.Draw(big)
        try:
            d2.text((W // 2, H), char, fill=255, font=font, anchor="ms")
        except Exception:
            d2.text((0, H), char, fill=255, font=font)
        bbox = big.getbbox()
        if bbox:
            x0, y0, x1, y1 = bbox
            crop = big.crop((x0, y0, x1, y1))
            cw, ch = crop.size
            ox = max(0, (W - cw) // 2)
            oy = max(0, (H - ch) // 2)
            img.paste(crop, (ox, oy))
    else:
        draw = ImageDraw.Draw(img)
        try:
            draw.text((W // 2, baseline_y), char, fill=255, font=font, anchor="ms")
        except Exception:
            draw.text((0, baseline_y), char, fill=255, font=font)

    bm = [[0] * W for _ in range(H)]
    px = img.load()
    for y in range(H):
        for x in range(W):
            if px[x, y] >= threshold:
                bm[y][x] = 1
    return bm


def bm_to_bytes(bm, W, H):
    """bm[y][x] → [[b0..bP-1] × W] в формате GDDRAM."""
    pages = (H + 7) // 8
    cols = []
    for x in range(W):
        col = [0] * pages
        for y in range(H):
            if bm[y][x]:
                col[y // 8] |= (1 << (y % 8))
        cols.append(col)
    return cols


def glyph_comment(char):
    cp = ord(char)
    if char == " ":
        return "U+0020 SPACE"
    if char.isprintable():
        return f"U+{cp:04X} {char}"
    return f"U+{cp:04X}"


def parse_font_cpp(text):
    """Возвращает (W, H, [(comment, char, bitmap), ...]) из C++ массива."""
    codepoints = []
    cp_match = re.search(r'Codepoints\s*\[\s*\d*\s*\]\s*=\s*\{(.*?)\};', text, re.S)
    if cp_match:
        codepoints = [int(x, 16) for x in re.findall(r'0x([0-9A-Fa-f]+)', cp_match.group(1))]

    pat = re.compile(r'\{\s*//\s*([^\n\r]*)\r?\n(.*?)\n\s*\}\s*,?', re.S)
    glyphs = []
    W, H = 0, 0

    for idx, m in enumerate(pat.finditer(text)):
        comment = m.group(1).strip()
        body = m.group(2)

        cols_raw = re.findall(r'\{\s*((?:0x[0-9A-Fa-f]{1,2}\s*,?\s*)+)\}', body)
        if not cols_raw:
            continue

        cols = [[int(b, 16) for b in re.findall(r'0x([0-9A-Fa-f]{1,2})', c)] for c in cols_raw]
        cur_w = len(cols)
        pages = len(cols[0])
        if any(len(c) != pages for c in cols):
            continue

        cur_h = pages * 8
        if W == 0:
            W, H = cur_w, cur_h
        elif (cur_w, cur_h) != (W, H):
            continue

        bm = [[0] * W for _ in range(H)]
        for x, col_bytes in enumerate(cols):
            for p, byte_val in enumerate(col_bytes):
                for bit in range(8):
                    if (byte_val >> bit) & 1:
                        bm[p * 8 + bit][x] = 1

        ch = None
        if idx < len(codepoints):
            ch = chr(codepoints[idx])
        if not ch:
            if "SPACE" in comment:
                ch = " "
            else:
                cm = re.search(r"U\+([0-9A-Fa-f]{4,6})\s*(.?)", comment)
                if cm:
                    ch = cm.group(2) if cm.group(2).strip() else chr(int(cm.group(1), 16))
                else:
                    cm2 = re.search(r"'(.?)'", comment)
                    if cm2:
                        ch = cm2.group(1)
        if not ch:
            ch = "?"

        glyphs.append((comment, ch, bm))

    return W, H, glyphs


def write_cpp(glyphs_data, out_path, source_name, size, baseline, threshold, W, H):
    """glyphs_data: [(comment, char, bitmap), ...]"""
    pages = (H + 7) // 8
    lines = [
        "// ---------------------------------------------------------------------------",
        f"// Шрифт {W}x{H}: сгенерировано из {source_name}",
        f"// size={size}px  baseline={baseline}px  threshold={threshold}  matrix={W}x{H}",
        f"// Формат GDDRAM: page0 = верхние 8 px, бит0 = верхний пиксель. Страниц: {pages}.",
        "// kBigFontCodepoints содержит Unicode-код символа для каждого глифа.",
        "// ---------------------------------------------------------------------------",
        "#include <Wire.h>",
        "#include <stdint.h>",
        "",
        f"#define BIG_FONT_GLYPH_COUNT {len(glyphs_data)}",
        f"#define BIG_FONT_WIDTH {W}",
        f"#define BIG_FONT_HEIGHT {H}",
        f"#define BIG_FONT_PAGES {pages}",
        "",
        f"extern const uint8_t kBigFont[BIG_FONT_GLYPH_COUNT][{W}][{pages}] = {{",
        "",
    ]
    for comment, char, bm in glyphs_data:
        g = bm_to_bytes(bm, W, H)
        lines.append(f"    {{ // {comment}")
        for i in range(0, W, 4):
            part = g[i:i + 4]
            lines.append(
                "        " +
                ", ".join(
                    "{" + ",".join(f"0x{b:02X}" for b in col) + "}"
                    for col in part
                ) +
                ","
            )
        lines.append("    },")
        lines.append("")
    lines.append("};")
    lines.append("")
    lines.append("extern const uint16_t kBigFontCodepoints[BIG_FONT_GLYPH_COUNT] = {")
    cps = [ord(c) for _, c, _ in glyphs_data]
    for i in range(0, len(cps), 8):
        chunk = cps[i:i + 8]
        lines.append("    " + ", ".join(f"0x{cp:04X}" for cp in chunk) + ",")
    lines.append("};")
    lines.append("")
    out_path.write_text("\n".join(lines), encoding="utf-8")


# ---------------------------------------------------------------- GUI
class TTFConverterGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("TTF → Bitmap Font Converter (настраиваемая сетка)")
        self.root.geometry("1240x880")

        self.font_path = None
        self.charset = DEFAULT_CHARSET
        self.chars = list(dict.fromkeys(DEFAULT_CHARSET))

        self.W = DEFAULT_W
        self.H = DEFAULT_H

        self.bitmaps = []
        self.current_idx = 0
        self.scale = 18
        self.dragging = None
        self._preview_boxes = []
        self._suppress_trace = False

        self._build_ui()
        self.root.bind("<Control-o>", lambda e: self.load_ttf())
        self.root.bind("<Control-s>", lambda e: self.save_cpp())

        # трассировка size/baseline для предупреждений
        self.size_var.trace_add("write", lambda *a: self._check_fit())
        self.baseline_var.trace_add("write", lambda *a: self._check_fit())

        self._update_grid_info()

    # ------------------------------------------------------ UI
    def _build_ui(self):
        menubar = tk.Menu(self.root)
        fm = tk.Menu(menubar, tearoff=0)
        fm.add_command(label="Загрузить TTF/OTF...", command=self.load_ttf)
        fm.add_command(label="Загрузить CPP...", command=self.load_cpp)
        fm.add_command(label="Сохранить как CPP...", command=self.save_cpp)
        fm.add_separator()
        fm.add_command(label="Выход", command=self.root.quit)
        menubar.add_cascade(label="Файл", menu=fm)
        self.root.config(menu=menubar)

        # ---- top: параметры рендера
        top = ttk.LabelFrame(self.root, text="Параметры рендера")
        top.pack(fill=tk.X, padx=6, pady=4)

        row = ttk.Frame(top)
        row.pack(fill=tk.X, padx=4, pady=4)

        ttk.Button(row, text="Загрузить TTF", command=self.load_ttf).pack(side=tk.LEFT, padx=2)
        ttk.Button(row, text="Загрузить CPP", command=self.load_cpp).pack(side=tk.LEFT, padx=2)
        ttk.Separator(row, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=6)

        ttk.Label(row, text="Size:").pack(side=tk.LEFT, padx=(2, 2))
        self.size_var = tk.IntVar(value=16)
        ttk.Spinbox(row, from_=6, to=48, textvariable=self.size_var, width=4).pack(side=tk.LEFT)

        ttk.Label(row, text="Baseline:").pack(side=tk.LEFT, padx=(8, 2))
        self.baseline_var = tk.IntVar(value=16)
        ttk.Spinbox(row, from_=0, to=63, textvariable=self.baseline_var, width=4).pack(side=tk.LEFT)

        ttk.Label(row, text="Порог:").pack(side=tk.LEFT, padx=(8, 2))
        self.threshold_var = tk.IntVar(value=128)
        ttk.Spinbox(row, from_=0, to=255, textvariable=self.threshold_var, width=4).pack(side=tk.LEFT)

        self.center_vert_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(row, text="Центрировать по вертикали",
                        variable=self.center_vert_var).pack(side=tk.LEFT, padx=(8, 2))

        ttk.Separator(row, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=6)

        ttk.Button(row, text="Перегенерировать всё", command=self.regenerate).pack(side=tk.LEFT, padx=(6, 2))
        ttk.Button(row, text="Перерисовать текущий", command=self.regen_current).pack(side=tk.LEFT, padx=2)
        ttk.Button(row, text="Сохранить CPP", command=self.save_cpp).pack(side=tk.RIGHT, padx=2)

        # ---- top2: сетка
        grid = ttk.LabelFrame(self.root, text="Сетка (матрица глифа)")
        grid.pack(fill=tk.X, padx=6, pady=(0, 4))

        row2 = ttk.Frame(grid)
        row2.pack(fill=tk.X, padx=4, pady=4)

        ttk.Label(row2, text="Ширина (px):").pack(side=tk.LEFT, padx=(2, 2))
        self.w_var = tk.IntVar(value=self.W)
        ttk.Spinbox(row2, from_=4, to=64, textvariable=self.w_var, width=4).pack(side=tk.LEFT)

        ttk.Label(row2, text="Высота (px):").pack(side=tk.LEFT, padx=(10, 2))
        self.h_var = tk.IntVar(value=self.H)
        ttk.Spinbox(row2, from_=8, to=64, textvariable=self.h_var, width=4).pack(side=tk.LEFT)

        ttk.Button(row2, text="Применить сетку", command=self.apply_grid).pack(side=tk.LEFT, padx=(10, 2))

        self.grid_info_var = tk.StringVar(value="")
        ttk.Label(row2, textvariable=self.grid_info_var, font=("Courier", 9)).pack(side=tk.LEFT, padx=(10, 0))

        ttk.Separator(row2, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=8)

        ttk.Label(row2, text="Пресеты:").pack(side=tk.LEFT, padx=(2, 2))
        ttk.Button(row2, text="16×24", command=lambda: self.set_grid(16, 24)).pack(side=tk.LEFT, padx=2)
        ttk.Button(row2, text="8×8", command=lambda: self.set_grid(8, 8)).pack(side=tk.LEFT, padx=2)
        ttk.Button(row2, text="8×16", command=lambda: self.set_grid(8, 16)).pack(side=tk.LEFT, padx=2)
        ttk.Button(row2, text="12×16", command=lambda: self.set_grid(12, 16)).pack(side=tk.LEFT, padx=2)
        ttk.Button(row2, text="32×32", command=lambda: self.set_grid(32, 32)).pack(side=tk.LEFT, padx=2)

        # ---- main paned
        main = ttk.PanedWindow(self.root, orient=tk.HORIZONTAL)
        main.pack(fill=tk.BOTH, expand=True, padx=6, pady=4)

        # left: glyph list
        left = ttk.Frame(main)
        main.add(left, weight=1)
        ttk.Label(left, text="Глифы", font=("", 10, "bold")).pack(anchor=tk.W)
        lf = ttk.Frame(left)
        lf.pack(fill=tk.BOTH, expand=True)
        self.glyph_list = tk.Listbox(lf, width=22, font=("Consolas", 10), exportselection=False)
        self.glyph_list.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb = ttk.Scrollbar(lf, orient=tk.VERTICAL, command=self.glyph_list.yview)
        self.glyph_list.config(yscrollcommand=sb.set)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self.glyph_list.bind("<<ListboxSelect>>", self.on_select)

        # center: editor
        center = ttk.Frame(main)
        main.add(center, weight=3)

        self.status_var = tk.StringVar(value="Загрузите TTF/OTF файл")
        ttk.Label(center, textvariable=self.status_var, font=("Courier", 9)).pack(anchor=tk.W)

        self.glyph_info_var = tk.StringVar(value="")
        ttk.Label(center, textvariable=self.glyph_info_var,
                  font=("Courier", 11, "bold")).pack(anchor=tk.W, pady=(4, 4))

        self.canvas_holder = ttk.Frame(center)
        self.canvas_holder.pack()
        self.canvas = tk.Canvas(self.canvas_holder,
                                width=self.W * self.scale, height=self.H * self.scale,
                                bg="white", highlightthickness=1, highlightbackground="black")
        self.canvas.pack()
        self.canvas.bind("<Button-1>", lambda e: self.on_press(e, 1))
        self.canvas.bind("<B1-Motion>", self.on_drag)
        self.canvas.bind("<Button-3>", lambda e: self.on_press(e, 0))
        self.canvas.bind("<B3-Motion>", self.on_drag)
        self.canvas.bind("<ButtonRelease-1>", lambda e: setattr(self, "dragging", None))
        self.canvas.bind("<ButtonRelease-3>", lambda e: setattr(self, "dragging", None))
        self.canvas.bind("<Left>", lambda e: self.change_glyph(-1))
        self.canvas.bind("<Right>", lambda e: self.change_glyph(1))
        self.canvas.bind("<Button-4>", lambda e: self._set_scale(self.scale + 1))
        self.canvas.bind("<Button-5>", lambda e: self._set_scale(self.scale - 1))
        self.canvas.bind("<MouseWheel>", self.on_wheel)
        self.canvas.bind("<Motion>", self.on_hover)
        self.canvas.focus_set()

        self.hover_var = tk.StringVar(value="")
        ttk.Label(center, textvariable=self.hover_var, font=("Courier", 8)).pack(anchor=tk.W)

        # preview strip
        ttk.Label(center, text="Превью — клик для выбора", font=("", 9)).pack(anchor=tk.W, pady=(8, 2))
        pf = ttk.Frame(center)
        pf.pack(fill=tk.X)
        self.preview_canvas = tk.Canvas(pf, height=80, bg="#f8f8f8", highlightthickness=1)
        self.preview_canvas.pack(side=tk.LEFT, fill=tk.X, expand=True)
        sbp = ttk.Scrollbar(pf, orient=tk.HORIZONTAL, command=self.preview_canvas.xview)
        self.preview_canvas.config(xscrollcommand=sbp.set)
        sbp.pack(side=tk.BOTTOM, fill=tk.X)
        self.preview_canvas.bind("<Button-1>", self.on_preview_click)

        # right: tools
        right = ttk.Frame(main)
        main.add(right, weight=1)

        ttk.Label(right, text="Масштаб", font=("", 10, "bold")).pack(anchor=tk.W, padx=4, pady=(0, 2))
        self.scale_var = tk.IntVar(value=self.scale)
        ttk.Spinbox(right, from_=4, to=40, textvariable=self.scale_var, width=6,
                    command=self.on_scale_change).pack(anchor=tk.W, padx=4)

        ttk.Separator(right).pack(fill=tk.X, pady=6)
        ttk.Button(right, text="Очистить глиф", command=self.clear_glyph).pack(fill=tk.X, padx=4, pady=2)
        ttk.Button(right, text="Инвертировать", command=self.invert_glyph).pack(fill=tk.X, padx=4, pady=2)

        ttk.Separator(right).pack(fill=tk.X, pady=6)
        ttk.Label(right, text="Набор символов", font=("", 10, "bold")).pack(anchor=tk.W, padx=4)
        ttk.Button(right, text="Стандартный", command=self.use_default_charset).pack(fill=tk.X, padx=4, pady=2)
        ttk.Button(right, text="Пользовательский...", command=self.use_custom_charset).pack(fill=tk.X, padx=4, pady=2)
        self.charset_info = tk.StringVar(value=f"{len(self.chars)} символов")
        ttk.Label(right, textvariable=self.charset_info, font=("Courier", 8)).pack(anchor=tk.W, padx=4)

        ttk.Separator(right).pack(fill=tk.X, pady=6)
        ttk.Label(right, text="Подсказки", font=("", 10, "bold")).pack(anchor=tk.W, padx=4)
        ttk.Label(right,
                  text="ЛКМ — рисовать\nПКМ — стирать\n← → — смена глифа\nКолесо — масштаб\nCtrl+O / Ctrl+S — файл",
                  justify=tk.LEFT, font=("Courier", 8)).pack(anchor=tk.W, padx=4, pady=4)

    # ------------------------------------------------------ сетка
    def _update_grid_info(self):
        pages = (self.H + 7) // 8
        self.grid_info_var.set(
            f"матрица {self.W}×{self.H}  •  страниц: {pages}  •  "
            f"в массиве: [N][{self.W}][{pages}]")

    def set_grid(self, w, h):
        self.w_var.set(w)
        self.h_var.set(h)
        self.apply_grid()

    def apply_grid(self):
        try:
            w = int(self.w_var.get())
            h = int(self.h_var.get())
        except Exception:
            messagebox.showerror("Ошибка", "Ширина/высота должны быть числами")
            return
        if w < 4 or w > 64 or h < 8 or h > 64:
            messagebox.showerror("Ошибка", "Ширина: 4..64, высота: 8..64")
            return

        if self.bitmaps:
            msg = (
                f"Размер матрицы изменится на {w}×{h}.\n"
                "Все правки пикселей будут потеряны "
                + ("(глифы будут перерисованы из TTF)." if self.font_path else "(исходного TTF нет, сетка очистится).")
                + "\nПродолжить?"
            )
            if not messagebox.askyesno("Применить сетку", msg):
                self.w_var.set(self.W)
                self.h_var.set(self.H)
                return

        self.W = w
        self.H = h

        # ---- автоподгонка size/baseline под новую высоту ----
        new_size = max(6, min(48, int(round(h * 0.85))))
        self._suppress_trace = True
        self.size_var.set(new_size)
        self._suppress_trace = False

        ascent = None
        if self.font_path:
            try:
                tmp_font = ImageFont.truetype(self.font_path, size=new_size)
                ascent, _descent = tmp_font.getmetrics()
            except Exception:
                ascent = None

        if ascent is None:
            new_baseline = max(1, min(h - 2, int(round(h * 0.7))))
        else:
            new_baseline = min(ascent, h - 2)

        self._suppress_trace = True
        self.baseline_var.set(new_baseline)
        self._suppress_trace = False

        self._update_grid_info()

        # масштаб канвы под новый размер
        self.scale = max(6, min(30, 360 // max(w, h)))
        self.scale_var.set(self.scale)
        self.canvas.config(width=self.W * self.scale, height=self.H * self.scale)

        if self.font_path:
            self.regenerate(force=True)
        else:
            if self.bitmaps:
                self.bitmaps = [[[0] * self.W for _ in range(self.H)] for _ in self.chars]
            self.render()
            self._draw_preview()
            self._check_fit()

    # ------------------------------------------------------ проверка влезания
    def _check_fit(self):
        if self._suppress_trace or not self.font_path:
            return
        try:
            size = int(self.size_var.get())
            baseline = int(self.baseline_var.get())
            f = ImageFont.truetype(self.font_path, size=size)
            ascent, descent = f.getmetrics()
        except Exception:
            return
        msgs = []
        if ascent + descent > self.H:
            msgs.append(f"ascent+descent={ascent+descent} > H={self.H}")
        if ascent > baseline:
            msgs.append(f"ascent={ascent} > baseline={baseline}")
        if baseline > self.H:
            msgs.append(f"baseline={baseline} > H={self.H}")
        if msgs:
            self.status_var.set(
                "WARN: " + "; ".join(msgs) +
                " — уменьшите Size / поднимите Baseline / увеличьте Height")
        else:
            self.status_var.set(
                f"OK: {Path(self.font_path).name}  size={size}  baseline={baseline}  "
                f"ascent/descent={ascent}/{descent}  grid={self.W}×{self.H}")

    # ------------------------------------------------------ файлы
    def load_ttf(self):
        path = filedialog.askopenfilename(
            filetypes=[("Шрифты", "*.ttf *.otf *.TTF *.OTF"), ("Все файлы", "*.*")]
        )
        if not path:
            return
        self.font_path = path

        try:
            f = ImageFont.truetype(self.font_path, size=int(self.size_var.get()))
            ascent, descent = f.getmetrics()
        except Exception as e:
            messagebox.showerror("Ошибка", f"Не удалось открыть шрифт:\n{e}")
            return

        # если текущий size не влезает — уменьшаем
        if ascent + descent > self.H:
            new_size = max(6, min(48, int(round(self.H * 0.85))))
            self._suppress_trace = True
            self.size_var.set(new_size)
            self._suppress_trace = False
            try:
                f = ImageFont.truetype(self.font_path, size=new_size)
                ascent, descent = f.getmetrics()
            except Exception:
                pass

        # baseline в пределах высоты
        if self.baseline_var.get() > self.H - 1:
            self._suppress_trace = True
            self.baseline_var.set(max(1, min(self.H - 2, ascent)))
            self._suppress_trace = False

        try:
            self.regenerate(force=True)
        except Exception as e:
            messagebox.showerror("Ошибка", f"Не удалось обработать шрифт:\n{e}")

    def load_cpp(self):
        path = filedialog.askopenfilename(
            filetypes=[("CPP файлы", "*.cpp *.h *.hpp"), ("Все файлы", "*.*")]
        )
        if not path:
            return
        try:
            text = Path(path).read_text(encoding="utf-8", errors="replace")
            W, H, glyphs = parse_font_cpp(text)
        except Exception as e:
            messagebox.showerror("Ошибка", f"Не удалось прочитать CPP:\n{e}")
            return
        if not glyphs:
            messagebox.showerror("Ошибка", "Глифы в файле не найдены")
            return

        self.W, self.H = W, H
        self._suppress_trace = True
        self.w_var.set(self.W)
        self.h_var.set(self.H)
        self._suppress_trace = False

        self.chars = [ch for _, ch, _ in glyphs]
        self.bitmaps = [bm for _, _, bm in glyphs]
        self.charset = "".join(self.chars)
        self.charset_info.set(f"{len(self.chars)} символов (из CPP)")
        self.font_path = None
        self.current_idx = 0

        self.scale = max(6, min(30, 360 // max(self.W, self.H)))
        self.scale_var.set(self.scale)
        self.canvas.config(width=self.W * self.scale, height=self.H * self.scale)

        self._update_grid_info()
        self._refresh_list()
        self.render()
        self._draw_preview()
        self.status_var.set(f"Загружено {len(self.chars)} глифов ({W}×{H}) из {Path(path).name}")

    def save_cpp(self):
        if not self.bitmaps:
            messagebox.showwarning("Нет данных", "Сначала загрузите TTF или CPP файл")
            return
        path = filedialog.asksaveasfilename(
            defaultextension=".cpp",
            filetypes=[("CPP файлы", "*.cpp"), ("Все файлы", "*.*")]
        )
        if not path:
            return
        data = [(glyph_comment(ch), ch, self.bitmaps[i]) for i, ch in enumerate(self.chars)]
        write_cpp(
            data, Path(path),
            Path(self.font_path).name if self.font_path else "unknown",
            int(self.size_var.get()), int(self.baseline_var.get()),
            int(self.threshold_var.get()),
            self.W, self.H,
        )
        self.status_var.set(f"Сохранено: {path}")
        messagebox.showinfo("Готово", f"Файл сохранён:\n{path}")

    # ------------------------------------------------------ регенерация
    def regenerate(self, force=False):
        if not self.font_path:
            if not force:
                messagebox.showwarning("Нет шрифта", "Сначала загрузите TTF/OTF")
            return
        size = int(self.size_var.get())
        baseline = int(self.baseline_var.get())
        threshold = int(self.threshold_var.get())
        center_vert = bool(self.center_vert_var.get())

        font = ImageFont.truetype(self.font_path, size=size)
        ascent, descent = font.getmetrics()

        if ascent + descent > self.H:
            self.status_var.set(
                f"WARN: ascent+descent={ascent+descent} > {self.H} — уменьшите Size или увеличьте высоту")
        elif ascent > baseline and not center_vert:
            self.status_var.set(
                f"WARN: ascent={ascent} > baseline={baseline} — верхушки обрезаются")
        else:
            self.status_var.set(
                f"OK: {Path(self.font_path).name}  size={size}  baseline={baseline}  "
                f"ascent/descent={ascent}/{descent}  grid={self.W}×{self.H}")

        old_char = self.chars[self.current_idx] if self.chars else None
        self.bitmaps = [
            render_glyph(font, ch, baseline, self.W, self.H, threshold, center_vert)
            for ch in self.chars
        ]

        if old_char and old_char in self.chars:
            self.current_idx = self.chars.index(old_char)
        else:
            self.current_idx = 0

        self._refresh_list()
        self.render()
        self._draw_preview()

    def regen_current(self):
        if not self.font_path or not self.chars:
            return
        size = int(self.size_var.get())
        baseline = int(self.baseline_var.get())
        threshold = int(self.threshold_var.get())
        center_vert = bool(self.center_vert_var.get())
        font = ImageFont.truetype(self.font_path, size=size)
        ch = self.chars[self.current_idx]
        self.bitmaps[self.current_idx] = render_glyph(
            font, ch, baseline, self.W, self.H, threshold, center_vert)
        self.render()
        self._draw_preview()

    # ------------------------------------------------------ charset
    def use_default_charset(self):
        self.charset = DEFAULT_CHARSET
        self.chars = list(dict.fromkeys(DEFAULT_CHARSET))
        self.charset_info.set(f"{len(self.chars)} символов")
        if self.font_path:
            self.regenerate()

    def use_custom_charset(self):
        dlg = tk.Toplevel(self.root)
        dlg.title("Пользовательский набор символов")
        dlg.geometry("520x320")
        ttk.Label(dlg, text="Введите символы (дубликаты убираются):").pack(padx=8, pady=(8, 4), anchor=tk.W)
        text = tk.Text(dlg, height=8, font=("Courier", 12))
        text.pack(fill=tk.BOTH, expand=True, padx=8, pady=4)
        text.insert("1.0", self.charset)
        info = tk.StringVar(value="")
        ttk.Label(dlg, textvariable=info, font=("Courier", 9)).pack(padx=8, anchor=tk.W)

        def update_info(*_):
            s = text.get("1.0", "end-1c")
            info.set(f"Символов: {len(s)}, уникальных: {len(dict.fromkeys(s))}")
        text.bind("<KeyRelease>", update_info)
        update_info()

        def ok():
            s = text.get("1.0", "end-1c")
            self.charset = s
            self.chars = list(dict.fromkeys(s))
            self.charset_info.set(f"{len(self.chars)} символов")
            dlg.destroy()
            if self.font_path:
                self.regenerate()

        bf = ttk.Frame(dlg)
        bf.pack(fill=tk.X, padx=8, pady=8)
        ttk.Button(bf, text="Отмена", command=dlg.destroy).pack(side=tk.RIGHT)
        ttk.Button(bf, text="OK", command=ok).pack(side=tk.RIGHT, padx=4)

    # ------------------------------------------------------ список
    def _refresh_list(self):
        self.glyph_list.delete(0, tk.END)
        for i, ch in enumerate(self.chars):
            self.glyph_list.insert(tk.END, f"{i:3d}  {glyph_comment(ch)}")
        if self.chars:
            self._select_list(self.current_idx)

    def _select_list(self, idx):
        if not self.chars:
            return
        idx = max(0, min(idx, len(self.chars) - 1))
        self.glyph_list.selection_clear(0, tk.END)
        self.glyph_list.selection_set(idx)
        self.glyph_list.see(idx)

    def on_select(self, event):
        sel = self.glyph_list.curselection()
        if sel:
            self.current_idx = sel[0]
            self.render()
            self._draw_preview()

    # ------------------------------------------------------ канва
    def render(self):
        c = self.canvas
        c.delete("all")
        if not self.bitmaps:
            # пустая сетка
            s = self.scale
            W, H = self.W * s, self.H * s
            c.create_rectangle(0, 0, W, H, fill="white", outline="black")
            for x in range(self.W + 1):
                c.create_line(x * s, 0, x * s, H, fill="#e8e8e8")
            for y in range(self.H + 1):
                c.create_line(0, y * s, W, y * s, fill="#e8e8e8")
            return

        bm = self.bitmaps[self.current_idx]
        ch = self.chars[self.current_idx]
        s = self.scale
        W, H = self.W * s, self.H * s

        c.create_rectangle(0, 0, W, H, fill="white", outline="black")
        for x in range(self.W + 1):
            c.create_line(x * s, 0, x * s, H, fill="#e8e8e8")
        for y in range(self.H + 1):
            c.create_line(0, y * s, W, y * s, fill="#e8e8e8")
        for y in range(8, self.H, 8):
            c.create_line(0, y * s, W, y * s, fill="#e88", width=2, dash=(4, 2))

        for y in range(self.H):
            for x in range(self.W):
                if bm[y][x]:
                    c.create_rectangle(x * s + 1, y * s + 1,
                                       (x + 1) * s - 1, (y + 1) * s - 1,
                                       fill="black", outline="black")
        self.glyph_info_var.set(
            f"Глиф {self.current_idx}: {glyph_comment(ch)}  "
            f"({self.W}×{self.H}, ×{s})")

    def _draw_preview(self):
        c = self.preview_canvas
        c.delete("all")
        self._preview_boxes = []
        if not self.bitmaps:
            return
        pad = 6
        x = pad
        for i, bm in enumerate(self.bitmaps):
            for y in range(self.H):
                for x2 in range(self.W):
                    if bm[y][x2]:
                        c.create_rectangle(x + x2, pad + y,
                                           x + x2 + 1, pad + y + 1,
                                           fill="black", outline="")
            color = "#4477dd" if i == self.current_idx else "#cccccc"
            width = 2 if i == self.current_idx else 1
            c.create_rectangle(x, pad, x + self.W, pad + self.H,
                               outline=color, width=width)
            self._preview_boxes.append((x, pad, x + self.W, pad + self.H, i))
            x += self.W + pad
        c.config(scrollregion=(0, 0, x, self.H + 2 * pad))

    def on_preview_click(self, event):
        cx = self.preview_canvas.canvasx(event.x)
        cy = self.preview_canvas.canvasy(event.y)
        for x0, y0, x1, y1, idx in self._preview_boxes:
            if x0 <= cx <= x1 and y0 <= cy <= y1:
                self.current_idx = idx
                self._select_list(idx)
                self.render()
                self._draw_preview()
                return

    def on_hover(self, event):
        if not self.bitmaps:
            self.hover_var.set("")
            return
        x = event.x // self.scale
        y = event.y // self.scale
        if 0 <= x < self.W and 0 <= y < self.H:
            bm = self.bitmaps[self.current_idx]
            self.hover_var.set(
                f"x={x:2d}  y={y:2d}  page={y // 8}  bit={y % 8}  значение={bm[y][x]}"
            )
        else:
            self.hover_var.set("")

    # ------------------------------------------------------ масштаб
    def on_wheel(self, event):
        self._set_scale(self.scale + (1 if event.delta > 0 else -1))

    def _set_scale(self, new_scale):
        new_scale = max(4, min(40, new_scale))
        if new_scale != self.scale:
            self.scale = new_scale
            self.scale_var.set(new_scale)
            self.canvas.config(width=self.W * self.scale, height=self.H * self.scale)
            self.render()

    def on_scale_change(self):
        try:
            s = int(self.scale_var.get())
        except Exception:
            return
        self._set_scale(s)

    def change_glyph(self, delta):
        if not self.chars:
            return
        self.current_idx = (self.current_idx + delta) % len(self.chars)
        self._select_list(self.current_idx)
        self.render()
        self._draw_preview()

    # ------------------------------------------------------ редактирование
    def _pixel_at(self, event):
        x = event.x // self.scale
        y = event.y // self.scale
        if 0 <= x < self.W and 0 <= y < self.H:
            return x, y
        return None

    def on_press(self, event, val):
        self.canvas.focus_set()
        if not self.bitmaps:
            return
        p = self._pixel_at(event)
        if not p:
            return
        x, y = p
        bm = self.bitmaps[self.current_idx]
        if bm[y][x] != val:
            bm[y][x] = val
            self.render()
            self._draw_preview()
        self.dragging = val

    def on_drag(self, event):
        if self.dragging is None or not self.bitmaps:
            return
        p = self._pixel_at(event)
        if not p:
            return
        x, y = p
        bm = self.bitmaps[self.current_idx]
        if bm[y][x] != self.dragging:
            bm[y][x] = self.dragging
            self.render()
            self._draw_preview()

    def clear_glyph(self):
        if not self.bitmaps:
            return
        bm = self.bitmaps[self.current_idx]
        for y in range(self.H):
            for x in range(self.W):
                bm[y][x] = 0
        self.render()
        self._draw_preview()

    def invert_glyph(self):
        if not self.bitmaps:
            return
        bm = self.bitmaps[self.current_idx]
        for y in range(self.H):
            for x in range(self.W):
                bm[y][x] = 1 - bm[y][x]
        self.render()
        self._draw_preview()


def main():
    try:
        root = tk.Tk()
        TTFConverterGUI(root)
        root.mainloop()
    except Exception as e:
        if os.name == "nt":
            import ctypes
            ctypes.windll.user32.MessageBoxW(0, f"Критическая ошибка:\n{e}", "Ошибка", 0x10)
        raise


if __name__ == "__main__":
    main()
       
