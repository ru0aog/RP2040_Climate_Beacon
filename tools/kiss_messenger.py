#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
KISS TNC Messenger & File Transfer (AX.25 UI-кадры)
Строгое следование стандарту KISS TNC (Chepponis & Karn) и AX.25 v2.2.
Совместимо с RP2040_CW_Beacon (режим АПРС / KISS), Direwolf, UZ7HO SoundModem.
"""

import base64
import os
import queue
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, scrolledtext, ttk
import zlib

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None


# ============================================================================
# Стандартный кодек AX.25 v2.2 (UI-кадры) и KISS TNC (SLIP framing)
# ============================================================================

KISS_FEND = 0xC0
KISS_FESC = 0xDB
KISS_TFEND = 0xDC
KISS_TFESC = 0xDD

KISS_CMD_DATA = 0x00
KISS_CMD_TXDELAY = 0x01
KISS_CMD_P = 0x02
KISS_CMD_SLOTTIME = 0x03
KISS_CMD_TXTAIL = 0x04
KISS_CMD_FULLDUPLEX = 0x05
KISS_CMD_RETURN = 0xFF


def encode_ax25_addr(call_ssid: str, is_last: bool, repeated: bool = False) -> bytes:
    """Кодирование одного 7-байтного адресного поля AX.25."""
    s = call_ssid.strip().upper()
    if "-" in s:
        call_part, ssid_part = s.split("-", 1)
        try:
            ssid = int(ssid_part) & 0x0F
        except ValueError:
            ssid = 0
    else:
        call_part = s
        ssid = 0

    call_padded = call_part[:6].ljust(6, " ")
    out = bytearray(7)
    for i, ch in enumerate(call_padded):
        out[i] = (ord(ch) & 0x7F) << 1

    # Биты SSID байта: C R R SSID(4) E
    ssid_byte = 0x60 | ((ssid & 0x0F) << 1)
    if repeated:
        ssid_byte |= 0x80
    if is_last:
        ssid_byte |= 0x01
    out[6] = ssid_byte
    return bytes(out)


def decode_ax25_addr(raw7: bytes) -> tuple[str, bool, bool]:
    """Декодирование 7-байтного адресного поля AX.25 -> (CALL-SSID, is_last, repeated)."""
    chars = [chr((b >> 1) & 0x7F) for b in raw7[:6]]
    call = "".join(chars).strip()
    ssid_b = raw7[6]
    ssid = (ssid_b >> 1) & 0x0F
    is_last = bool(ssid_b & 0x01)
    repeated = bool(ssid_b & 0x80)
    full = f"{call}-{ssid}" if ssid > 0 else call
    return full, is_last, repeated


def build_ax25_ui_frame(src: str, dst: str, path: str, info: bytes) -> bytes:
    """Сборка сырого кадра AX.25 UI (без флагов 0x7E и без FCS)."""
    digis = [p.strip() for p in path.split(",") if p.strip()] if path.strip() else []
    digis = digis[:8]

    frame = bytearray()
    frame += encode_ax25_addr(dst or "APRS", is_last=False)
    frame += encode_ax25_addr(src or "N0CALL", is_last=(len(digis) == 0))
    for idx, d in enumerate(digis):
        frame += encode_ax25_addr(d, is_last=(idx == len(digis) - 1))

    frame.append(0x03)  # Control: UI frame
    frame.append(0xF0)  # PID: No layer 3 protocol
    frame += info
    return bytes(frame)


def parse_ax25_ui_frame(frame: bytes) -> str:
    """Человекочитаемое представление принятого или отправленного кадра AX.25."""
    if len(frame) < 16:
        return f"<короткий кадр {len(frame)} Б>: {frame.hex(' ').upper()}"
    addrs = []
    pos = 0
    while pos + 7 <= len(frame):
        addr_str, is_last, rep = decode_ax25_addr(frame[pos:pos + 7])
        if rep and len(addrs) >= 2:
            addr_str += "*"
        addrs.append(addr_str)
        pos += 7
        if is_last:
            break
    if len(addrs) < 2 or pos + 2 > len(frame):
        return f"<некорректный заголовок AX.25>: {frame.hex(' ').upper()}"

    dst = addrs[0]
    src = addrs[1]
    via = ("," + ",".join(addrs[2:])) if len(addrs) > 2 else ""
    ctrl = frame[pos]
    pid = frame[pos + 1]
    info = frame[pos + 2:]
    try:
        info_txt = info.decode("utf-8")
    except UnicodeDecodeError:
        info_txt = info.decode("cp1251", errors="replace")
    return f"{src}>{dst}{via} [Ctrl=0x{ctrl:02X} PID=0x{pid:02X}]: {info_txt}"


def kiss_encode(cmd: int, payload: bytes = b"", port: int = 0) -> bytes:
    """Упаковка команды и полезной нагрузки в стандартный KISS-фрейм."""
    out = bytearray([KISS_FEND])
    if cmd == KISS_CMD_RETURN:
        out.append(KISS_CMD_RETURN)
        out.append(KISS_FEND)
        return bytes(out)

    type_byte = ((port & 0x0F) << 4) | (cmd & 0x0F)
    raw = bytes([type_byte]) + payload
    for b in raw:
        if b == KISS_FEND:
            out.append(KISS_FESC)
            out.append(KISS_TFEND)
        elif b == KISS_FESC:
            out.append(KISS_FESC)
            out.append(KISS_TFESC)
        else:
            out.append(b)
    out.append(KISS_FEND)
    return bytes(out)


class KissStreamDecoder:
    """Потоковый декодер входящих KISS-фреймов."""

    def __init__(self):
        self._buf = bytearray()
        self._in_frame = False
        self._escape = False

    def feed(self, data: bytes) -> list[tuple[int, int, bytes]]:
        frames = []
        for b in data:
            if b == KISS_FEND:
                if self._in_frame and len(self._buf) >= 1:
                    t = self._buf[0]
                    if t == KISS_CMD_RETURN:
                        frames.append((0, KISS_CMD_RETURN, b""))
                    else:
                        port = (t >> 4) & 0x0F
                        cmd = t & 0x0F
                        frames.append((port, cmd, bytes(self._buf[1:])))
                self._buf.clear()
                self._in_frame = True
                self._escape = False
                continue

            if not self._in_frame:
                continue

            if b == KISS_FESC:
                self._escape = True
                continue
            if self._escape:
                self._escape = False
                if b == KISS_TFEND:
                    b = KISS_FEND
                elif b == KISS_TFESC:
                    b = KISS_FESC
            self._buf.append(b)
        return frames


# ============================================================================
# Графический интерфейс KISS TNC Messenger
# ============================================================================

class KissMessengerApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("KISS TNC Messenger & File Transfer (AX.25)")
        self.geometry("740x610")
        self.minsize(680, 540)

        self.ser = None
        self.rx_thread = None
        self.stop_rx = threading.Event()
        self.ui_q = queue.Queue()

        self.tx_count = 0
        self.rx_count = 0
        self.msg_seq = 1

        self.file_path_var = tk.StringVar()
        self.file_stop_flag = threading.Event()
        self.file_sending = False

        # Буфер сборки входящих файлов: {filename: {"total": N, "crc": int, "chunks": {idx: bytes}}}
        self.rx_files = {}

        self._build_ui()
        self._refresh_ports()
        self.after(80, self._poll_queue)

    def _build_ui(self):
        # 1. Верхняя панель подключения COM-порта
        top = ttk.Frame(self, padding=(8, 6))
        top.pack(fill="x")

        self.lamp_canvas = tk.Canvas(top, width=16, height=16, highlightthickness=0)
        self.lamp_canvas.pack(side="left", padx=(0, 4))
        self.lamp_oval = self.lamp_canvas.create_oval(2, 2, 14, 14, fill="#888888", outline="#555555")

        self.lamp_lbl = ttk.Label(top, text="DISCONNECTED", font=("Segoe UI", 9, "bold"), width=13)
        self.lamp_lbl.pack(side="left", padx=(0, 8))

        ttk.Label(top, text="Порт:").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(top, textvariable=self.port_var, width=10, state="readonly")
        self.port_cb.pack(side="left", padx=3)

        ttk.Button(top, text="↻", width=3, command=self._refresh_ports).pack(side="left", padx=(0, 6))

        ttk.Label(top, text="Бод:").pack(side="left")
        self.baud_var = tk.StringVar(value="115200")
        baud_cb = ttk.Combobox(
            top, textvariable=self.baud_var, width=8, state="readonly",
            values=["115200", "57600", "38400", "19200", "9600", "4800", "1200"]
        )
        baud_cb.pack(side="left", padx=3)

        self.conn_btn = ttk.Button(top, text="Подключить", width=12, command=self._toggle_connect)
        self.conn_btn.pack(side="left", padx=6)

        ttk.Button(
            top, text="Выход из KISS (0xFF)", width=18,
            command=self._send_kiss_exit
        ).pack(side="right", padx=(4, 0))
        ttk.Button(
            top, text="Вход в KISS", width=13,
            command=self._send_kiss_enter
        ).pack(side="right")

        # 2. Блок адресации AX.25
        addr_fr = ttk.LabelFrame(self, text="Адресация AX.25 (UI-кадр: Control=0x03, PID=0xF0)", padding=(8, 6))
        addr_fr.pack(fill="x", padx=8, pady=4)

        ttk.Label(addr_fr, text="От кого:").pack(side="left")
        self.src_var = tk.StringVar(value="RU0AOG-7")
        ttk.Entry(addr_fr, textvariable=self.src_var, width=12).pack(side="left", padx=(4, 12))

        ttk.Label(addr_fr, text="Кому:").pack(side="left")
        self.dst_var = tk.StringVar(value="APRS")
        ttk.Entry(addr_fr, textvariable=self.dst_var, width=12).pack(side="left", padx=(4, 12))

        ttk.Label(addr_fr, text="Путь (Digi):").pack(side="left")
        self.path_var = tk.StringVar(value="WIDE1-1")
        ttk.Entry(addr_fr, textvariable=self.path_var, width=22).pack(side="left", padx=(4, 0), fill="x", expand=True)

        # 3. Блок локальных параметров KISS TNC и таймингов
        kiss_fr = ttk.LabelFrame(self, text="Параметры KISS TNC и тайминги (локальные настройки порта)", padding=(8, 6))
        kiss_fr.pack(fill="x", padx=8, pady=4)

        row_k1 = ttk.Frame(kiss_fr)
        row_k1.pack(fill="x", pady=(0, 4))

        ttk.Label(row_k1, text="TXDELAY (×10мс):").pack(side="left")
        self.txd_var = tk.StringVar(value="30")
        ttk.Entry(row_k1, textvariable=self.txd_var, width=5).pack(side="left", padx=(3, 8))

        ttk.Label(row_k1, text="Persistence:").pack(side="left")
        self.pers_var = tk.StringVar(value="63")
        ttk.Entry(row_k1, textvariable=self.pers_var, width=5).pack(side="left", padx=(3, 8))

        ttk.Label(row_k1, text="SlotTime:").pack(side="left")
        self.slot_var = tk.StringVar(value="10")
        ttk.Entry(row_k1, textvariable=self.slot_var, width=5).pack(side="left", padx=(3, 8))

        ttk.Label(row_k1, text="FullDuplex:").pack(side="left")
        self.fdup_var = tk.StringVar(value="0")
        ttk.Combobox(row_k1, textvariable=self.fdup_var, values=["0", "1"], width=3, state="readonly").pack(side="left", padx=(3, 8))

        ttk.Button(row_k1, text="Применить KISS TNC", command=self._send_kiss_params).pack(side="right")

        row_k2 = ttk.Frame(kiss_fr)
        row_k2.pack(fill="x", pady=(0, 4))

        ttk.Label(row_k2, text="Макс. Info (байт):").pack(side="left")
        self.max_info_var = tk.StringVar(value="100")
        max_e = ttk.Entry(row_k2, textvariable=self.max_info_var, width=6)
        max_e.pack(side="left", padx=(3, 12))
        max_e.bind("<KeyRelease>", lambda _e: self._recalc_file_info())

        ttk.Label(row_k2, text="Пауза между пакетами файла (сек):").pack(side="left")
        self.gap_var = tk.StringVar(value="2.0")
        gap_e = ttk.Entry(row_k2, textvariable=self.gap_var, width=6)
        gap_e.pack(side="left", padx=(3, 12))
        gap_e.bind("<KeyRelease>", lambda _e: self._recalc_file_info())

        self.hex_dump_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(row_k2, text="Показывать HEX KISS-фреймов", variable=self.hex_dump_var).pack(side="right")

        row_k3 = ttk.Frame(kiss_fr)
        row_k3.pack(fill="x")

        ttk.Label(row_k3, text="Частота эфира (Гц):").pack(side="left")
        self.rf_freq_var = tk.StringVar(value="144800000")
        ttk.Entry(row_k3, textvariable=self.rf_freq_var, width=11).pack(side="left", padx=(3, 10))

        ttk.Label(row_k3, text="Скорость эфира (бод):").pack(side="left")
        self.rf_baud_var = tk.StringVar(value="1200")
        ttk.Combobox(
            row_k3, textvariable=self.rf_baud_var, width=6, state="readonly",
            values=["1200", "300", "600", "2400"]
        ).pack(side="left", padx=(3, 10))

        ttk.Button(
            row_k3, text="Применить частоту/скорость к модему",
            command=self._apply_rf_to_beacon
        ).pack(side="right")

        # 4. Вкладки: Сообщения / Передача файла / Сборка принятого файла
        nb = ttk.Notebook(self)
        nb.pack(fill="both", expand=True, padx=8, pady=4)

        # --- Вкладка 1: Сообщения ---
        tab_msg = ttk.Frame(nb, padding=8)
        nb.add(tab_msg, text="  Сообщения  ")

        msg_top = ttk.Frame(tab_msg)
        msg_top.pack(fill="x", pady=(0, 6))

        ttk.Label(msg_top, text="Сообщение:").pack(side="left")
        self.msg_var = tk.StringVar()
        msg_entry = ttk.Entry(msg_top, textvariable=self.msg_var)
        msg_entry.pack(side="left", fill="x", expand=True, padx=6)
        msg_entry.bind("<Return>", lambda _e: self._send_message())

        ttk.Button(msg_top, text="Отправить", width=12, command=self._send_message).pack(side="left")

        msg_opts = ttk.Frame(tab_msg)
        msg_opts.pack(fill="x", pady=(0, 6))

        self.aprs_fmt_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(
            msg_opts,
            text="Формат APRS Message (:КОМУ     :текст{№)",
            variable=self.aprs_fmt_var
        ).pack(side="left")

        ttk.Button(msg_opts, text="Очистить монитор", command=self._clear_log).pack(side="right")

        self.log_box = scrolledtext.ScrolledText(tab_msg, height=14, font=("Consolas", 9), state="disabled")
        self.log_box.pack(fill="both", expand=True)
        self.log_box.tag_config("tx", foreground="#0B5394")
        self.log_box.tag_config("rx", foreground="#137333")
        self.log_box.tag_config("sys", foreground="#666666")
        self.log_box.tag_config("err", foreground="#B91C1C")

        # --- Вкладка 2: Передача файла ---
        tab_file = ttk.Frame(nb, padding=10)
        nb.add(tab_file, text="  Передача файла  ")

        f_row1 = ttk.Frame(tab_file)
        f_row1.pack(fill="x", pady=(0, 8))
        ttk.Label(f_row1, text="Файл:").pack(side="left")
        ttk.Entry(f_row1, textvariable=self.file_path_var).pack(side="left", fill="x", expand=True, padx=6)
        ttk.Button(f_row1, text="Обзор...", width=10, command=self._browse_file).pack(side="left")

        f_row2 = ttk.Frame(tab_file)
        f_row2.pack(fill="x", pady=(0, 8))
        ttk.Label(f_row2, text="Кодировка:").pack(side="left")
        self.file_enc_var = tk.StringVar(value="b64")
        ttk.Radiobutton(
            f_row2, text="Base64 (любые файлы)", variable=self.file_enc_var, value="b64",
            command=self._recalc_file_info
        ).pack(side="left", padx=(6, 12))
        ttk.Radiobutton(
            f_row2, text="Текст UTF-8 (без перекодировки)", variable=self.file_enc_var, value="utf8",
            command=self._recalc_file_info
        ).pack(side="left")

        f_row3 = ttk.Frame(tab_file)
        f_row3.pack(fill="x", pady=(0, 8))
        self.file_hdr_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(
            f_row3,
            text="Добавлять заголовок чанка (F:имя:№/всего:CRC16|данные) для автосборки на приёме",
            variable=self.file_hdr_var,
            command=self._recalc_file_info
        ).pack(side="left")

        self.file_info_lbl = ttk.Label(
            tab_file, text="Файл не выбран", font=("Segoe UI", 9, "bold"), foreground="#1E3A8A"
        )
        self.file_info_lbl.pack(fill="x", pady=(4, 10))

        self.prog_var = tk.DoubleVar(value=0.0)
        self.prog_bar = ttk.Progressbar(tab_file, variable=self.prog_var, maximum=100.0)
        self.prog_bar.pack(fill="x", pady=(0, 6))

        self.prog_lbl = ttk.Label(tab_file, text="Готов к передаче")
        self.prog_lbl.pack(fill="x", pady=(0, 12))

        f_btns = ttk.Frame(tab_file)
        f_btns.pack(fill="x")
        self.send_file_btn = ttk.Button(f_btns, text="▶ Передать файл", width=18, command=self._start_file_tx)
        self.send_file_btn.pack(side="left", padx=(0, 8))
        self.stop_file_btn = ttk.Button(f_btns, text="■ Стоп", width=12, command=self._stop_file_tx, state="disabled")
        self.stop_file_btn.pack(side="left")

        # --- Вкладка 3: Сборка принятого файла ---
        tab_rx = ttk.Frame(nb, padding=10)
        nb.add(tab_rx, text="  Сборка принятого файла  ")

        ttk.Label(
            tab_rx,
            text="При подключении к приёмному KISS TNC (SoundModem / Direwolf) входящие чанки F:имя:№/всего:CRC|... собираются автоматически:",
            wraplength=680
        ).pack(fill="x", pady=(0, 8))

        self.rx_files_list = tk.Listbox(tab_rx, height=8, font=("Consolas", 9))
        self.rx_files_list.pack(fill="both", expand=True, pady=(0, 8))

        rx_btns = ttk.Frame(tab_rx)
        rx_btns.pack(fill="x")
        ttk.Button(rx_btns, text="💾 Сохранить выбранный файл...", command=self._save_assembled_file).pack(side="left", padx=(0, 8))
        ttk.Button(rx_btns, text="Очистить буфер", command=self._clear_rx_files).pack(side="left")

        # 5. Нижняя строка статуса
        status_fr = ttk.Frame(self, relief="sunken", padding=(8, 3))
        status_fr.pack(fill="x", side="bottom")
        self.status_var = tk.StringVar(value="Отключено | TX кадров: 0 | RX кадров: 0")
        ttk.Label(status_fr, textvariable=self.status_var, font=("Segoe UI", 9)).pack(side="left")

    # ------------------------------------------------------------------------
    # Управление COM-портом
    # ------------------------------------------------------------------------

    def _refresh_ports(self):
        if serial is None:
            self.port_cb["values"] = []
            return
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_cb["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def _toggle_connect(self):
        if self.ser and self.ser.is_open:
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        if serial is None:
            messagebox.showerror("Ошибка", "Не установлена библиотека pyserial (pip install pyserial).")
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("Порт не выбран", "Выберите COM-порт KISS TNC.")
            return
        baud = int(self.baud_var.get())
        try:
            self.ser = serial.Serial(port, baudrate=baud, timeout=0.1, write_timeout=2.0)
        except Exception as e:
            messagebox.showerror("Ошибка открытия порта", f"Не удалось открыть {port}:\n{e}")
            return

        self.stop_rx.clear()
        self.rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self.rx_thread.start()

        self.conn_btn.config(text="Отключить")
        self.lamp_canvas.itemconfig(self.lamp_oval, fill="#16A34A", outline="#15803D")
        self.lamp_lbl.config(text="KISS READY")
        self._log(f"Порт {port} ({baud} бод) открыт в режиме KISS TNC.", "sys")
        self._update_status()

    def _disconnect(self):
        self.file_stop_flag.set()
        self.stop_rx.set()
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.conn_btn.config(text="Подключить")
        self.lamp_canvas.itemconfig(self.lamp_oval, fill="#888888", outline="#555555")
        self.lamp_lbl.config(text="DISCONNECTED")
        self._log("Порт закрыт.", "sys")
        self._update_status()

    def _write_kiss(self, frame_bytes: bytes, log_desc: str = ""):
        if not (self.ser and self.ser.is_open):
            raise RuntimeError("COM-порт не подключён")
        self.ser.write(frame_bytes)
        self.ser.flush()
        self.tx_count += 1
        if log_desc:
            self.ui_q.put(("log", log_desc, "tx"))
        if self.hex_dump_var.get():
            self.ui_q.put(("log", f"KISS TX [{len(frame_bytes)} B]: {frame_bytes.hex(' ').upper()}", "sys"))
        self.ui_q.put(("status", None, None))

    def _send_kiss_enter(self):
        if not (self.ser and self.ser.is_open):
            messagebox.showwarning("Нет подключения", "Сначала подключите COM-порт.")
            return
        try:
            self.ser.write(b"\r\nSYSMODE APRS\r\n")
            self.ser.flush()
            self._log("Отправлена команда входа в режим АПРС (SYSMODE APRS)", "sys")
        except Exception as e:
            self._log(f"Ошибка отправки: {e}", "err")

    def _apply_rf_to_beacon(self):
        if not (self.ser and self.ser.is_open):
            messagebox.showwarning("Нет подключения", "Сначала подключите COM-порт.")
            return
        freq_s = self.rf_freq_var.get().strip()
        baud_s = self.rf_baud_var.get().strip()
        try:
            f = int(freq_s)
            b = int(baud_s)
            if not (8000 <= f <= 256000000) or b not in (300, 600, 1200, 2400):
                raise ValueError("Недопустимая частота (8000..256000000 Гц) или скорость")
        except Exception as e:
            messagebox.showerror("Ошибка параметров", str(e))
            return

        def _worker():
            try:
                # 1. Стандартный выход из KISS (0xC0 0xFF 0xC0)
                self.ser.write(kiss_encode(KISS_CMD_RETURN) + b"\r\n")
                self.ser.flush()
                time.sleep(0.12)
                # 2. Установка частоты и скорости в ОЗУ (без износа Flash)
                self.ser.write(f"GAPRS {f} {b}\r\n".encode("ascii"))
                self.ser.flush()
                time.sleep(0.12)
                # 3. Возврат в режим KISS TNC
                self.ser.write(b"SYSMODE APRS\r\n")
                self.ser.flush()
                self.ui_q.put(("log", f"Модем перестроен: {f} Гц, {b} бод (KISS активен)", "sys"))
            except Exception as ex:
                self.ui_q.put(("log", f"Ошибка перестройки модема: {ex}", "err"))

        threading.Thread(target=_worker, daemon=True).start()

    def _send_kiss_exit(self):
        if not (self.ser and self.ser.is_open):
            messagebox.showwarning("Нет подключения", "Сначала подключите COM-порт.")
            return
        try:
            pkt = kiss_encode(KISS_CMD_RETURN)
            self._write_kiss(pkt, "KISS RETURN (0xC0 0xFF 0xC0) — выход из режима KISS")
        except Exception as e:
            self._log(f"Ошибка отправки: {e}", "err")

    def _send_kiss_params(self):
        if not (self.ser and self.ser.is_open):
            messagebox.showwarning("Нет подключения", "Сначала подключите COM-порт.")
            return
        try:
            txd = max(0, min(255, int(self.txd_var.get())))
            pers = max(0, min(255, int(self.pers_var.get())))
            slot = max(0, min(255, int(self.slot_var.get())))
            fdup = 1 if self.fdup_var.get() == "1" else 0

            blob = (
                kiss_encode(KISS_CMD_TXDELAY, bytes([txd])) +
                kiss_encode(KISS_CMD_P, bytes([pers])) +
                kiss_encode(KISS_CMD_SLOTTIME, bytes([slot])) +
                kiss_encode(KISS_CMD_FULLDUPLEX, bytes([fdup]))
            )
            self.ser.write(blob)
            self.ser.flush()
            self._log(f"KISS параметры отправлены: TXDELAY={txd}, P={pers}, SLOT={slot}, FULLDUPLEX={fdup}", "sys")
        except Exception as e:
            messagebox.showerror("Ошибка", f"Некорректные параметры KISS:\n{e}")

    # ------------------------------------------------------------------------
    # Отправка сообщений
    # ------------------------------------------------------------------------

    def _get_max_info(self) -> int:
        try:
            v = int(self.max_info_var.get())
            return max(16, min(256, v))
        except ValueError:
            return 100

    def _send_message(self):
        txt = self.msg_var.get().strip()
        if not txt:
            return
        if not (self.ser and self.ser.is_open):
            messagebox.showwarning("Нет подключения", "Сначала подключите COM-порт.")
            return

        src = self.src_var.get().strip() or "N0CALL"
        dst = self.dst_var.get().strip() or "APRS"
        path = self.path_var.get().strip()
        max_info = self._get_max_info()

        if self.aprs_fmt_var.get():
            addressee = dst.upper()[:9].ljust(9, " ")
            seq_str = f"{self.msg_seq % 1000:03d}"
            self.msg_seq += 1
            payload_str = f":{addressee}:{txt}{{{seq_str}"
        else:
            payload_str = txt

        info_bytes = payload_str.encode("utf-8")
        if len(info_bytes) > max_info:
            info_bytes = info_bytes[:max_info]
            self._log(f"Внимание: текст обрезан до лимита {max_info} байт.", "sys")

        ax25 = build_ax25_ui_frame(src, dst, path, info_bytes)
        kiss_pkt = kiss_encode(KISS_CMD_DATA, ax25)
        try:
            self._write_kiss(kiss_pkt, f"TX >> {parse_ax25_ui_frame(ax25)}")
            self.msg_var.set("")
        except Exception as e:
            self._log(f"Ошибка передачи: {e}", "err")

    # ------------------------------------------------------------------------
    # Подготовка и передача файла по частям
    # ------------------------------------------------------------------------

    def _browse_file(self):
        p = filedialog.askopenfilename(title="Выберите файл для передачи по KISS TNC")
        if p:
            self.file_path_var.set(p)
            self._recalc_file_info()

    def _build_file_chunks(self, path: str) -> list[bytes]:
        with open(path, "rb") as f:
            raw = f.read()

        max_info = self._get_max_info()
        use_b64 = (self.file_enc_var.get() == "b64")
        use_hdr = self.file_hdr_var.get()

        encoded = base64.b64encode(raw) if use_b64 else raw
        fname = os.path.basename(path)[:16].replace(":", "_").replace("|", "_")
        crc16 = zlib.crc32(raw) & 0xFFFF

        if not use_hdr:
            return [encoded[i:i + max_info] for i in range(0, len(encoded), max_info)] or [b""]

        sample_hdr = f"F:{fname}:999/999:{crc16:04X}|".encode("utf-8")
        data_per_pkt = max(8, max_info - len(sample_hdr))
        raw_parts = [encoded[i:i + data_per_pkt] for i in range(0, len(encoded), data_per_pkt)] or [b""]
        total = len(raw_parts)

        chunks = []
        for idx, part in enumerate(raw_parts, start=1):
            hdr = f"F:{fname}:{idx}/{total}:{crc16:04X}|".encode("utf-8")
            chunks.append(hdr + part)
        return chunks

    def _recalc_file_info(self):
        p = self.file_path_var.get().strip()
        if not p or not os.path.isfile(p):
            self.file_info_lbl.config(text="Файл не выбран")
            return
        try:
            fsize = os.path.getsize(p)
            chunks = self._build_file_chunks(p)
            gap = max(0.2, float(self.gap_var.get() or "2.0"))
            air_b = int(self.rf_baud_var.get() or "1200")
            pkt_dur = 3.2 if air_b <= 300 else 0.9
            est_sec = int(len(chunks) * (gap + pkt_dur))
            self.file_info_lbl.config(
                text=f"Размер файла: {fsize} Б | Пакетов AX.25: {len(chunks)} (до {self._get_max_info()} Б) | Оценка времени ({air_b} бод): ~{est_sec} с"
            )
        except Exception as e:
            self.file_info_lbl.config(text=f"Ошибка чтения файла: {e}")

    def _start_file_tx(self):
        if self.file_sending:
            return
        if not (self.ser and self.ser.is_open):
            messagebox.showwarning("Нет подключения", "Сначала подключите COM-порт.")
            return
        p = self.file_path_var.get().strip()
        if not p or not os.path.isfile(p):
            messagebox.showwarning("Файл не выбран", "Выберите существующий файл.")
            return

        try:
            chunks = self._build_file_chunks(p)
            gap = max(0.1, float(self.gap_var.get() or "2.0"))
        except Exception as e:
            messagebox.showerror("Ошибка", str(e))
            return

        src = self.src_var.get().strip() or "N0CALL"
        dst = self.dst_var.get().strip() or "APRS"
        path = self.path_var.get().strip()

        self.file_sending = True
        self.file_stop_flag.clear()
        self.send_file_btn.config(state="disabled")
        self.stop_file_btn.config(state="normal")
        self.prog_var.set(0.0)

        def _worker():
            total = len(chunks)
            try:
                for idx, chunk in enumerate(chunks, start=1):
                    if self.file_stop_flag.is_set():
                        self.ui_q.put(("file_done", f"Передача прервана на пакете {idx - 1}/{total}", False))
                        return
                    ax25 = build_ax25_ui_frame(src, dst, path, chunk)
                    kiss_pkt = kiss_encode(KISS_CMD_DATA, ax25)
                    self._write_kiss(kiss_pkt, f"TX FILE [{idx}/{total}] >> {parse_ax25_ui_frame(ax25)}")
                    pct = (idx * 100.0) / total
                    self.ui_q.put(("file_prog", (pct, f"Отправлен пакет {idx} из {total} ({pct:.0f}%)"), None))

                    if idx < total:
                        t_end = time.time() + gap
                        while time.time() < t_end:
                            if self.file_stop_flag.is_set():
                                break
                            time.sleep(0.05)

                self.ui_q.put(("file_done", f"Файл успешно передан ({total} пакетов)", True))
            except Exception as e:
                self.ui_q.put(("file_done", f"Ошибка при передаче файла: {e}", False))

        threading.Thread(target=_worker, daemon=True).start()

    def _stop_file_tx(self):
        self.file_stop_flag.set()

    # ------------------------------------------------------------------------
    # Приём кадров KISS TNC и сборка файлов
    # ------------------------------------------------------------------------

    def _rx_loop(self):
        decoder = KissStreamDecoder()
        while not self.stop_rx.is_set():
            try:
                if not (self.ser and self.ser.is_open):
                    break
                n = self.ser.in_waiting
                data = self.ser.read(n if n > 0 else 1)
                if not data:
                    continue
                if self.hex_dump_var.get():
                    self.ui_q.put(("log", f"RAW RX [{len(data)} B]: {data.hex(' ').upper()}", "sys"))
                for port, cmd, payload in decoder.feed(data):
                    self.ui_q.put(("kiss_rx", (port, cmd, payload), None))
            except Exception as e:
                if not self.stop_rx.is_set():
                    self.ui_q.put(("log", f"Ошибка чтения порта: {e}", "err"))
                break

    def _handle_rx_frame(self, port: int, cmd: int, payload: bytes):
        self.rx_count += 1
        if cmd == KISS_CMD_RETURN:
            self._log("RX << KISS RETURN (0xFF)", "rx")
        elif cmd == KISS_CMD_DATA:
            desc = parse_ax25_ui_frame(payload)
            self._log(f"RX [P{port}] << {desc}", "rx")
            self._try_collect_file_chunk(payload)
        else:
            self._log(f"RX [P{port}] CMD=0x{cmd:02X}: {payload.hex(' ').upper()}", "rx")
        self._update_status()

    def _try_collect_file_chunk(self, ax25: bytes):
        pos = 0
        while pos + 7 <= len(ax25):
            is_last = bool(ax25[pos + 6] & 0x01)
            pos += 7
            if is_last:
                break
        if pos + 2 > len(ax25):
            return
        info = ax25[pos + 2:]
        if not info.startswith(b"F:") or b"|" not in info:
            return
        hdr_bytes, body = info.split(b"|", 1)
        try:
            parts = hdr_bytes.decode("utf-8").split(":")
            if len(parts) != 4:
                return
            _, fname, frac, crc_hex = parts
            idx_s, tot_s = frac.split("/")
            idx, tot = int(idx_s), int(tot_s)
            crc_val = int(crc_hex, 16)
        except Exception:
            return

        entry = self.rx_files.setdefault(fname, {"total": tot, "crc": crc_val, "chunks": {}})
        entry["total"] = tot
        entry["crc"] = crc_val
        entry["chunks"][idx] = body
        self._refresh_rx_files_list()

    def _refresh_rx_files_list(self):
        self.rx_files_list.delete(0, tk.END)
        for fname, info in self.rx_files.items():
            got = len(info["chunks"])
            tot = info["total"]
            status = "ГОТОВ" if got >= tot else f"{got}/{tot}"
            self.rx_files_list.insert(tk.END, f"{fname} — пакетов: {status} (CRC16={info['crc']:04X})")

    def _save_assembled_file(self):
        sel = self.rx_files_list.curselection()
        if not sel:
            messagebox.showinfo("Выбор файла", "Выберите файл из списка принятых.")
            return
        fname = list(self.rx_files.keys())[sel[0]]
        info = self.rx_files[fname]
        ordered = b"".join(info["chunks"][i] for i in sorted(info["chunks"].keys()))

        try:
            decoded = base64.b64decode(ordered, validate=True)
            data_to_save = decoded
        except Exception:
            data_to_save = ordered

        real_crc = zlib.crc32(data_to_save) & 0xFFFF
        crc_ok = (real_crc == info["crc"])
        save_path = filedialog.asksaveasfilename(initialfile=fname, title="Сохранить собранный файл")
        if not save_path:
            return
        with open(save_path, "wb") as f:
            f.write(data_to_save)
        msg = f"Файл сохранён ({len(data_to_save)} Б). Контрольная сумма CRC16: {'OK' if crc_ok else 'НЕ СОВПАЛА'}."
        messagebox.showinfo("Сохранение файла", msg)

    def _clear_rx_files(self):
        self.rx_files.clear()
        self._refresh_rx_files_list()

    def _log(self, text: str, tag: str = "sys"):
        ts = time.strftime("%H:%M:%S")
        self.log_box.config(state="normal")
        self.log_box.insert(tk.END, f"{ts} {text}\n", tag)
        self.log_box.see(tk.END)
        self.log_box.config(state="disabled")

    def _clear_log(self):
        self.log_box.config(state="normal")
        self.log_box.delete("1.0", tk.END)
        self.log_box.config(state="disabled")

    def _update_status(self):
        conn = f"Подключено: {self.port_var.get()} ({self.baud_var.get()} бод)" if (self.ser and self.ser.is_open) else "Отключено"
        self.status_var.set(f"{conn} | TX кадров: {self.tx_count} | RX кадров: {self.rx_count}")

    def _poll_queue(self):
        try:
            while True:
                kind, a, b = self.ui_q.get_nowait()
                if kind == "log":
                    self._log(a, b)
                elif kind == "status":
                    self._update_status()
                elif kind == "kiss_rx":
                    self._handle_rx_frame(*a)
                elif kind == "file_prog":
                    pct, lbl = a
                    self.prog_var.set(pct)
                    self.prog_lbl.config(text=lbl)
                elif kind == "file_done":
                    self.file_sending = False
                    self.send_file_btn.config(state="normal")
                    self.stop_file_btn.config(state="disabled")
                    self.prog_lbl.config(text=a)
                    self._log(a, "sys" if b else "err")
        except queue.Empty:
            pass
        self.after(80, self._poll_queue)


if __name__ == "__main__":
    app = KissMessengerApp()
    app.mainloop()

