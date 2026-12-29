#!/usr/bin/env python3
"""FontEditor — редактор битмап-шрифта 16×24 (формат C++ массива kBigFont16x24)."""
import re
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from pathlib import Path

GLYPH_W = 16
GLYPH_H = 24


# --------------------------------------------------------------------------- парсер
def parse_font(text):
    """Возвращает [(comment, [[b0,b1,b2] × 16]), ...]."""
    pat = re.compile(r'\{\s*//\s*([^\n\r]*)\r?\n(.*?)\n\s*\},', re.S)
    glyphs = []
    for m in pat.finditer(text):
        comment = m.group(1).strip()
        body = m.group(2)
        triples = re.findall(
            r'\{\s*0x([0-9A-Fa-f]{2})\s*,\s*0x([0-9A-Fa-f]{2})\s*,\s*0x([0-9A-Fa-f]{2})\s*\}',
            body
        )
        if len(triples) == 16:
            g = [[int(a, 16), int(b, 16), int(c, 16)] for a, b, c in triples]
            glyphs.append((comment, g))
    return glyphs


def glyph_to_bitmap(g):
    bm = [[0] * GLYPH_W for _ in range(GLYPH_H)]
    for x, (p0, p1, p2) in enumerate(g):
        for bit in range(8):
            if (p0 >> bit) & 1: bm[bit][x] = 1
            if (p1 >> bit) & 1: bm[8 + bit][x] = 1
            if (p2 >> bit) & 1: bm[16 + bit][x] = 1
    return bm


def bitmap_to_glyph(bm):
    out = []
    for x in range(GLYPH_W):
        b = [0, 0, 0]
        for y in range(GLYPH_H):
            if bm[y][x]:
                b[y // 8] |= 1 << (y % 8)
        out.append(b)
    return out


def zhang_suen_thin(bm):
    """Тоньшит битмап до 1-px скелета."""
    img = [row[:] for row in bm]
    changed = True
    while changed:
        changed = False
        for step in (0, 1):
            remove = []
            for y in range(1, GLYPH_H - 1):
                for x in range(1, GLYPH_W - 1):
                    if img[y][x] != 1:
                        continue
                    p2 = img[y-1][x]; p3 = img[y-1][x+1]; p4 = img[y][x+1]
                    p5 = img[y+1][x+1]; p6 = img[y+1][x]; p7 = img[y+1][x-1]
                    p8 = img[y][x-1]; p9 = img[y-1][x-1]
                    B = p2 + p3 + p4 + p5 + p6 + p7 + p8 + p9
                    if B < 2 or B > 6: continue
                    seq = [p2, p3, p4, p5, p6, p7, p8, p9, p2]
                    A = sum(1 for i in range(8) if seq[i] == 0 and seq[i+1] == 1)
                    if A != 1: continue
                    if step == 0:
                        if p2 * p4 * p6 != 0: continue
                        if p4 * p6 * p8 != 0: continue
                    else:
                        if p2 * p4 * p8 != 0: continue
                        if p2 * p6 * p8 != 0: continue
                    remove.append((y, x))
            if remove:
                changed = True
                for y, x in remove:
                    img[y][x] = 0
    return img


# --------------------------------------------------------------------------- редактор
class FontEditor:
    def __init__(self, root):
        self.root = root
        self.root.title("FontEditor 16×24")
        self.glyphs = []          # [(comment, bitmap)]
        self.current_idx = 0
        self.scale = 20
        self.dragging = None
        self.undo_stack = []
        self.redo_stack = []
        self._build_ui()
        self._bind_keys()

    # ---------- UI
    def _build_ui(self):
        menubar = tk.Menu(self.root)
        fm = tk.Menu(menubar, tearoff=0)
        fm.add_command(label="Открыть CPP...", command=self.load_file, accelerator="Ctrl+O")
        fm.add_command(label="Сохранить CPP...", command=self.save_file, accelerator="Ctrl+S")
        fm.add_separator()
        fm.add_command(label="Выход", command=self.root.quit)
        menubar.add_cascade(label="Файл", menu=fm)

        em = tk.Menu(menubar, tearoff=0)
        em.add_command(label="Отменить", command=self.undo, accelerator="Ctrl+Z")
        em.add_command(label="Повторить", command=self.redo, accelerator="Ctrl+Y")
        menubar.add_cascade(label="Правка", menu=em)
        self.root.config(menu=menubar)

        main = ttk.PanedWindow(self.root, orient=tk.HORIZONTAL)
        main.pack(fill=tk.BOTH, expand=True)

        # Left: список глифов
        left = ttk.Frame(main)
        main.add(left, weight=1)
        ttk.Label(left, text="Глифы").pack(anchor=tk.W, padx=4)
        lf = ttk.Frame(left); lf.pack(fill=tk.BOTH, expand=True)
        self.glyph_list = tk.Listbox(lf, width=28, font=("Courier", 9), exportselection=False)
        self.glyph_list.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb = ttk.Scrollbar(lf, orient=tk.VERTICAL, command=self.glyph_list.yview)
        self.glyph_list.config(yscrollcommand=sb.set); sb.pack(side=tk.RIGHT, fill=tk.Y)
        self.glyph_list.bind("<<ListboxSelect>>", self.on_select)

        # Center: канва
        center = ttk.Frame(main); main.add(center, weight=3)
        self.status_var = tk.StringVar(value="Файл не загружен")
        ttk.Label(center, textvariable=self.status_var, font=("Courier", 9)).pack(anchor=tk.W, padx=4)
        self.glyph_info_var = tk.StringVar(value="")
        ttk.Label(center, textvariable=self.glyph_info_var, font=("Courier", 10, "bold")).pack(anchor=tk.W, padx=4)

        self.canvas = tk.Canvas(center, width=GLYPH_W * self.scale, height=GLYPH_H * self.scale,
                                bg="white", highlightthickness=1, highlightbackground="black")
        self.canvas.pack(padx=4, pady=4)

        self.hover_var = tk.StringVar(value="")
        ttk.Label(center, textvariable=self.hover_var, font=("Courier", 9)).pack(anchor=tk.W, padx=4)

        self.canvas.bind("<Button-1>", lambda e: self.on_press(e, 1))
        self.canvas.bind("<B1-Motion>", self.on_drag)
        self.canvas.bind("<ButtonRelease-1>", lambda e: setattr(self, 'dragging', None))
        self.canvas.bind("<Button-3>", lambda e: self.on_press(e, 0))
        self.canvas.bind("<B3-Motion>", self.on_drag)
        self.canvas.bind("<ButtonRelease-3>", lambda e: setattr(self, 'dragging', None))
        self.canvas.bind("<Motion>", self.on_hover)

        # Right: инструменты
        right = ttk.Frame(main); main.add(right, weight=1)
        ttk.Label(right, text="Масштаб").pack(anchor=tk.W, padx=4, pady=(4, 0))
        self.scale_var = tk.IntVar(value=self.scale)
        sbx = ttk.Spinbox(right, from_=8, to=48, textvariable=self.scale_var, width=6)
        sbx.pack(anchor=tk.W, padx=4)
        sbx.bind("<Return>", lambda e: self.on_scale_change())
        sbx.bind("<<Increment>>", lambda e: self.on_scale_change())
        sbx.bind("<<Decrement>>", lambda e: self.on_scale_change())
        ttk.Button(right, text="Применить масштаб", command=self.on_scale_change).pack(fill=tk.X, padx=4, pady=2)

        ttk.Separator(right).pack(fill=tk.X, pady=6)
        ttk.Button(right, text="Очистить глиф", command=self.clear_glyph).pack(fill=tk.X, padx=4, pady=2)
        ttk.Button(right, text="Инвертировать", command=self.invert_glyph).pack(fill=tk.X, padx=4, pady=2)

        ttk.Separator(right).pack(fill=tk.X, pady=6)
        ttk.Label(right, text="Утоньшение (Zhang-Suen)").pack(anchor=tk.W, padx=4)
        ttk.Button(right, text="Текущий глиф", command=self.thin_current).pack(fill=tk.X, padx=4, pady=2)
        ttk.Button(right, text="Все (17..N)", command=self.thin_all).pack(fill=tk.X, padx=4, pady=2)

        ttk.Separator(right).pack(fill=tk.X, pady=6)
        ttk.Label(right, text="Подсказки").pack(anchor=tk.W, padx=4)
        ttk.Label(right,
                  text="ЛКМ — рисовать\nПКМ — стирать\n← → — смена глифа\nCtrl+Z / Ctrl+Y — undo/redo",
                  justify=tk.LEFT, font=("Courier", 8)).pack(anchor=tk.W, padx=4)

    def _bind_keys(self):
        self.root.bind("<Control-o>", lambda e: self.load_file())
        self.root.bind("<Control-s>", lambda e: self.save_file())
        self.root.bind("<Control-z>", lambda e: self.undo())
        self.root.bind("<Control-Z>", lambda e: self.redo())
        self.root.bind("<Control-y>", lambda e: self.redo())
        self.canvas.bind("<Left>", lambda e: self.change_glyph(-1))
        self.canvas.bind("<Right>", lambda e: self.change_glyph(1))
        self.canvas.bind("<Up>", lambda e: self.change_glyph(-1))
        self.canvas.bind("<Down>", lambda e: self.change_glyph(1))

    # ---------- Undo / Redo
    def _snapshot(self):
        return (self.current_idx,
                [(c, [row[:] for row in bm]) for c, bm in self.glyphs])

    def push_undo(self):
        self.undo_stack.append(self._snapshot())
        if len(self.undo_stack) > 50:
            self.undo_stack.pop(0)
        self.redo_stack.clear()

    def undo(self):
        if not self.undo_stack:
            return
        self.redo_stack.append(self._snapshot())
        idx, glyphs = self.undo_stack.pop()
        self.glyphs = glyphs
        self.current_idx = min(idx, len(glyphs) - 1) if glyphs else 0
        self._select_list(self.current_idx)
        self.render()

    def redo(self):
        if not self.redo_stack:
            return
        self.undo_stack.append(self._snapshot())
        idx, glyphs = self.redo_stack.pop()
        self.glyphs = glyphs
        self.current_idx = min(idx, len(glyphs) - 1) if glyphs else 0
        self._select_list(self.current_idx)
        self.render()

    # ---------- Файлы
    def load_file(self):
        path = filedialog.askopenfilename(
            filetypes=[("CPP файлы", "*.cpp *.h *.hpp"), ("Все файлы", "*.*")]
        )
        if not path:
            return
        try:
            text = Path(path).read_text(encoding="utf-8", errors="replace")
            raw = parse_font(text)
        except Exception as e:
            messagebox.showerror("Ошибка чтения", str(e)); return
        if not raw:
            messagebox.showerror("Ошибка", "Глифы в файле не найдены."); return
        self.glyphs = [(c, glyph_to_bitmap(g)) for c, g in raw]
        self.current_idx = 0
        self.undo_stack.clear(); self.redo_stack.clear()
        self._refresh_list()
        self.render()
        self.status_var.set(f"Загружено {len(self.glyphs)} глифов: {path}")

    def save_file(self):
        if not self.glyphs:
            messagebox.showwarning("Нет данных", "Сначала загрузите шрифт."); return
        path = filedialog.asksaveasfilename(
            defaultextension=".cpp",
            filetypes=[("CPP файлы", "*.cpp"), ("Все файлы", "*.*")]
        )
        if not path:
            return

        lines = [
            "// ---------------------------------------------------------------------------",
            "// Шрифт 16x24: отредактирован в FontEditor.",
            "// Формат: [символ][16 колонок][3 страницы], page0 = верхние 8 px, bit0 = верхний пиксель.",
            "// ---------------------------------------------------------------------------",
            "#include <Wire.h>",
            "#include <stdint.h>",
            "",
            f"#define BIG_FONT_GLYPH_COUNT {len(self.glyphs)}",
            "",
            f"extern const uint8_t kBigFont16x24[BIG_FONT_GLYPH_COUNT][16][3] = {{",
            "",
        ]
        for comment, bm in self.glyphs:
            g = bitmap_to_glyph(bm)
            safe = comment.replace("\n", " ").replace("\r", "")
            lines.append(f"    {{ // {safe}")
            for i in range(0, 16, 4):
                part = g[i:i + 4]
                lines.append("        " +
                             ", ".join(f"{{0x{a:02X},0x{b:02X},0x{c:02X}}}"
                                       for a, b, c in part) + ",")
            lines.append("    },")
            lines.append("")
        lines.append("};"); lines.append("")

        try:
            Path(path).write_text("\n".join(lines), encoding="utf-8")
        except Exception as e:
            messagebox.showerror("Ошибка записи", str(e)); return
        self.status_var.set(f"Сохранено: {path}")
        messagebox.showinfo("Готово", f"Файл сохранён:\n{path}")

    # ---------- Список
    def _refresh_list(self):
        self.glyph_list.delete(0, tk.END)
        for i, (comment, _) in enumerate(self.glyphs):
            self.glyph_list.insert(tk.END, f"{i:3d}  {comment[:40]}")
        if self.glyphs:
            self._select_list(0)

    def _select_list(self, idx):
        if not self.glyphs:
            return
        idx = max(0, min(idx, len(self.glyphs) - 1))
        self.glyph_list.selection_clear(0, tk.END)
        self.glyph_list.selection_set(idx)
        self.glyph_list.see(idx)

    def on_select(self, event):
        sel = self.glyph_list.curselection()
        if sel:
            self.current_idx = sel[0]
            self.render()

    def on_scale_change(self):
        try:
            self.scale = int(self.scale_var.get())
        except Exception:
            return
        self.scale = max(4, min(64, self.scale))
        self.scale_var.set(self.scale)
        self.canvas.config(width=GLYPH_W * self.scale, height=GLYPH_H * self.scale)
        self.render()

    def change_glyph(self, delta):
        if not self.glyphs:
            return
        new = (self.current_idx + delta) % len(self.glyphs)
        self.current_idx = new
        self._select_list(new)
        self.render()

    # ---------- Рендер
    def render(self):
        c = self.canvas
        c.delete("all")
        if not self.glyphs:
            return
        comment, bm = self.glyphs[self.current_idx]
        s = self.scale
        W, H = GLYPH_W * s, GLYPH_H * s

        c.create_rectangle(0, 0, W, H, fill="white", outline="black")
        for x in range(GLYPH_W + 1):
            c.create_line(x * s, 0, x * s, H, fill="#e8e8e8")
        for y in range(GLYPH_H + 1):
            c.create_line(0, y * s, W, y * s, fill="#e8e8e8")
        # границы страниц (page 0/1/2)
        for y in (8, 16):
            c.create_line(0, y * s, W, y * s, fill="#e88", width=2, dash=(4, 2))

        for y in range(GLYPH_H):
            for x in range(GLYPH_W):
                if bm[y][x]:
                    c.create_rectangle(x * s + 1, y * s + 1,
                                       (x + 1) * s - 1, (y + 1) * s - 1,
                                       fill="black", outline="black")

        self.glyph_info_var.set(
            f"Глиф {self.current_idx}: {comment}  "
            f"({GLYPH_W}×{GLYPH_H}, масштаб {s}px)"
        )

    # ---------- Ввод
    def _pixel_at(self, event):
        x = event.x // self.scale
        y = event.y // self.scale
        if 0 <= x < GLYPH_W and 0 <= y < GLYPH_H:
            return x, y
        return None

    def on_press(self, event, val):
        self.canvas.focus_set()
        if not self.glyphs:
            return
        p = self._pixel_at(event)
        if not p:
            return
        x, y = p
        _, bm = self.glyphs[self.current_idx]
        if bm[y][x] != val:
            self.push_undo()
            bm[y][x] = val
            self.render()
        self.dragging = val

    def on_drag(self, event):
        if self.dragging is None or not self.glyphs:
            return
        p = self._pixel_at(event)
        if not p:
            return
        x, y = p
        _, bm = self.glyphs[self.current_idx]
        if bm[y][x] != self.dragging:
            bm[y][x] = self.dragging
            self.render()

    def on_hover(self, event):
        p = self._pixel_at(event)
        if p and self.glyphs:
            x, y = p
            _, bm = self.glyphs[self.current_idx]
            self.hover_var.set(
                f"x={x:2d}  y={y:2d}  page={y//8}  bit={y%8}  значение={bm[y][x]}"
            )
        else:
            self.hover_var.set("")

    # ---------- Инструменты
    def clear_glyph(self):
        if not self.glyphs:
            return
        self.push_undo()
        _, bm = self.glyphs[self.current_idx]
        for y in range(GLYPH_H):
            for x in range(GLYPH_W):
                bm[y][x] = 0
        self.render()

    def invert_glyph(self):
        if not self.glyphs:
            return
        self.push_undo()
        _, bm = self.glyphs[self.current_idx]
        for y in range(GLYPH_H):
            for x in range(GLYPH_W):
                bm[y][x] = 1 - bm[y][x]
        self.render()

    def thin_current(self):
        if not self.glyphs:
            return
        self.push_undo()
        comment, bm = self.glyphs[self.current_idx]
        self.glyphs[self.current_idx] = (comment, zhang_suen_thin(bm))
        self.render()

    def thin_all(self):
        if not self.glyphs:
            return
        n = len(self.glyphs)
        if n <= 17:
            messagebox.showinfo("Готово", "Глифы 17..N отсутствуют."); return
        if not messagebox.askyesno(
            "Подтверждение",
            f"Утоньшить глифы 17..{n - 1} (всего {n - 17})?\n"
            "Глифы 0..16 останутся без изменений."
        ):
            return
        self.push_undo()
        for i in range(17, n):
            comment, bm = self.glyphs[i]
            self.glyphs[i] = (comment, zhang_suen_thin(bm))
        self.render()
        messagebox.showinfo("Готово", f"Утоньшено {n - 17} глифов.")


def main():
    root = tk.Tk()
    root.geometry("1100x700")
    FontEditor(root)
    root.mainloop()


if __name__ == "__main__":
    main()