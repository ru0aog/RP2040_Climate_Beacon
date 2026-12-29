# ============================================================================  
# beacon_panel.py — панель управления маяком RP2040_CW_Beacon  
# Стек: Tkinter + pyserial + threading/queue (по образцу JTTY_receiver)  
# Протокол: команды GTX/STMON/TXSTOP, телеметрия [ST] state=.. mode=.. freq=..  
#           sym=i/N ch=U+XXXX  
# ============================================================================  
  
import datetime
import os
import queue  
import re  
import string
import struct
import sys
import threading  
import time
import traceback
import tkinter as tk  
from tkinter import ttk, scrolledtext, filedialog, messagebox  

try:
    from PIL import Image, ImageTk
except ImportError:
    Image = None
    ImageTk = None
  
try:  
    import serial  
    from serial.tools import list_ports  
except ImportError:  
    serial = None  
    list_ports = None  
  
# ----------------------------------------------------------------------------  
# Конфиг  
# ----------------------------------------------------------------------------  
BAUD          = 115200          # USB CDC — baud формальный, но pyserial требует  
READ_TIMEOUT  = 0.02            # с, короткий таймаут чтения без блокировки TX
RECONNECT_S   = 2.0             # пауза между попытками переподключения    
HB_PERIOD_MS  = 10000           # период PING (10 с)    
HB_TIMEOUT_S  = 12.0            # нет PONG дольше — NO LINK (с запасом к 10 с)    
HB_FLASH_MS   = 120             # длительность вспышки лампы на PONG    

APP_DIR       = os.path.dirname(os.path.abspath(sys.executable if getattr(sys, "frozen", False) else __file__))
LOG_TXT_FILE  = os.path.join(APP_DIR, "LOGGING.TXT")
  
MODES = [
    "CW", "RTTY", "HELL", "JTTY", "FT8", "WSPR", "AX25", "PSK31", "QRSS",
    "MFSK", "FSQ", "IFKP", "NAVTEX", "CONTESTIA", "DOMINOEX", "OLIVIA",
    "THOR", "SSTV", "WHELL", "RSID",
]

PARAM_HINT = {
    "CW": "WPM", "RTTY": "Бод", "RSID": "Код RSID",
    "WSPR": "Мощность", "FT8": "Режим FT", "SSTV": "Стандарт",
    "PSK31": "Скорость", "QRSS": "Режим", "AX25": "Скорость",
    "FSQ": "Скорость", "IFKP": "Скорость",
    "THOR": "Подмода", "DOMINOEX": "Подмода", "MFSK": "Подмода",
    "OLIVIA": "Тон/Полоса", "CONTESTIA": "Тон/Полоса",
    "NAVTEX": "", "JTTY": "", "HELL": "", "WHELL": "",
}
CW_WPM_PRESETS = ("12", "15", "18", "20", "25", "30", "35", "40")

# Подрежимы для многорежимных мод: имя -> (числовой_param_GTX, код_RSID_по_rsid_defs.cxx)
SUBMODE_MAP = {
    "SSTV": {
        "Robot 8 B/W (8с)": (8, 0),
        "Robot 12 B/W (12с)": (6, 0),
        "Robot 36 (36с)": (36, 0),
        "Robot 72 (72с)": (72, 0),
        "PD 50 (50с)": (50, 0),
        "PD 90 (90с)": (90, 0),
        "PD 120 HD (126с)": (120, 0),
        "PD 160 (161с)": (160, 0),
        "PD 180 HD (187с)": (181, 0),
        "PD 240 HD (248с)": (240, 0),
        "PD 290 HD (290с)": (290, 0),
        "Pasokon P3 HD (203с)": (3, 0),
        "Martin M1 (114с)": (1, 0),
        "Martin M2 (58с)": (2, 0),
        "Scottie S1 (110с)": (11, 0),
        "Scottie S2 (71с)": (12, 0),
        "Scottie DX (269с)": (76, 0),
        "Wraase SC2-180 (182с)": (180, 0),
    },
    "WSPR": {
        "0 дБм (1 мВт)": (0, 0), "3 дБм (2 мВт)": (3, 0),
        "10 дБм (10 мВт)": (10, 0), "13 дБм (20 мВт)": (13, 0),
        "17 дБм (50 мВт)": (17, 0), "20 дБм (100 мВт)": (20, 0),
        "23 дБм (200 мВт)": (23, 0), "27 дБм (500 мВт)": (27, 0),
        "30 дБм (1 Вт)": (30, 0), "37 дБм (5 Вт)": (37, 0),
    },
    "FT8": {
        "FT8 (8-FSK, 15с)": (8, 0),
        "FT4 (4-FSK, 7.5с)": (4, 0),
        "JS8 (FreeText)": (10, 0),
    },
    "PSK31": {
        "BPSK31 (31.25 бод)": (31, 1),
        "BPSK63 (62.5 бод)": (63, 2),
        "BPSK125 (125 бод)": (125, 4),
        "BPSK250 (250 бод)": (250, 126),
        "BPSK500 (500 бод)": (500, 173),
        "BPSK1000 (1000 бод)": (1000, 570),
    },
    "QRSS": {
        "QRSS3 (OOK, 3с)": (3, 0), "QRSS6 (OOK, 6с)": (6, 0), "QRSS10 (OOK, 10с)": (10, 0),
        "DFCW3 (FSK, 3с)": (103, 0), "DFCW6 (FSK, 6с)": (106, 0), "DFCW10 (FSK, 10с)": (110, 0),
        "FSKCW3 (FSK, 3с)": (203, 0), "FSKCW6 (FSK, 6с)": (206, 0), "FSKCW10 (FSK, 10с)": (210, 0),
    },
    "AX25": {
        "AFSK AX.25 300bd": (300, 35),
        "AFSK AX.25 600bd": (600, 0),
        "AFSK AX.25 1200bd": (1200, 36),
        "AFSK AX.25 2400bd": (2400, 0),
        "FSK G3RUH 4800bd": (94800, 0),
        "Manchester 1200bd": (81200, 0),
        "Manchester 2400bd": (82400, 0),
        "Manchester 3600bd": (83600, 0),
    },
    "FSQ": {
        "FSQ-1.5": (15, 0), "FSQ-2": (20, 0), "FSQ-3": (30, 0),
        "FSQ-4.5": (45, 0), "FSQ-6": (60, 0),
    },
    "IFKP": {
        "IFKP 0.5": (5, 1171), "IFKP 1.0": (10, 1171), "IFKP 2.0": (20, 1171),
    },
    "THOR": {
        "THOR Micro (2 бод)": (2, 693),
        "THOR 4 (3.9 бод)": (4, 136),
        "THOR 5 (5.4 бод)": (5, 139),
        "THOR 8 (7.8 бод)": (8, 137),
        "THOR 11 (10.8 бод)": (11, 143),
        "THOR 16 (15.6 бод)": (16, 138),
        "THOR 22 (21.5 бод)": (22, 145),
        "THOR 25x4 (25 бод)": (25, 639),
        "THOR 50x1 (50 бод)": (50, 649),
        "THOR 50x2 (50 бод)": (52, 653),
        "THOR 100 (100 бод)": (100, 658),
    },
    "DOMINOEX": {
        "EX 4": (4, 84), "EX 5": (5, 85), "EX 8": (8, 86),
        "EX 11": (11, 87), "EX 16": (16, 88), "EX 22": (22, 90),
    },
    "MFSK": {
        "MFSK-4": (4, 0), "MFSK-8": (8, 60), "MFSK-11": (11, 148),
        "MFSK-16": (16, 57), "MFSK-22": (22, 152), "MFSK-31": (31, 687),
        "MFSK-32": (32, 147), "MFSK-64": (64, 620), "MFSK-128": (128, 625),
    },
    "OLIVIA": {
        "4/125": (40125, 203), "4/250": (40250, 75),
        "8/250": (80250, 69), "8/500": (80500, 72),
        "16/500": (160500, 70), "16/1000": (161000, 73), "32/1000": (321000, 71),
    },
    "CONTESTIA": {
        "4/125": (40125, 204), "4/250": (40250, 55),
        "8/250": (80250, 49), "8/500": (80500, 52),
        "16/500": (160500, 50), "16/1000": (161000, 53), "32/1000": (321000, 51),
    },
}
SUBMODE_DEFAULTS = {
    "SSTV": "Robot 36 (36с)",
    "WSPR": "20 дБм (100 мВт)",
    "FT8": "FT8 (8-FSK, 15с)",
    "PSK31": "BPSK31 (31.25 бод)",
    "QRSS": "QRSS3 (OOK, 3с)",
    "AX25": "AFSK AX.25 300bd",
    "FSQ": "FSQ-4.5", "IFKP": "IFKP 1.0", "THOR": "THOR 11 (10.8 бод)",
    "DOMINOEX": "EX 8", "MFSK": "MFSK-16",
    "OLIVIA": "8/250", "CONTESTIA": "8/250",
}

RSID_NAMES = {
    "1": "BPSK31", "2": "BPSK63", "4": "BPSK125",
    "126": "BPSK250", "173": "BPSK500", "570": "BPSK1000",
    "26": "CW", "35": "PACKET 300", "36": "PACKET 1200",
    "39": "RTTY45", "40": "RTTY50", "41": "RTTY75",
    "81": "SSTV", "104": "FELD_HELL", "106": "HELL_80",
    "203": "OLIVIA 4/125", "75": "OLIVIA 4/250", "69": "OLIVIA 8/250",
    "72": "OLIVIA 8/500", "70": "OLIVIA 16/500", "73": "OLIVIA 16/1000", "71": "OLIVIA 32/1000",
    "204": "CONTESTIA 4/125", "55": "CONTESTIA 4/250", "49": "CONTESTIA 8/250",
    "52": "CONTESTIA 8/500", "50": "CONTESTIA 16/500", "53": "CONTESTIA 16/1000", "51": "CONTESTIA 32/1000",
    "60": "MFSK8", "148": "MFSK11", "57": "MFSK16", "152": "MFSK22",
    "687": "MFSK31", "147": "MFSK32", "620": "MFSK64", "625": "MFSK128",
    "693": "THOR Micro", "136": "THOR 4", "139": "THOR 5", "137": "THOR 8",
    "143": "THOR 11", "138": "THOR 16", "145": "THOR 22",
    "639": "THOR 25x4", "649": "THOR 50x1", "653": "THOR 50x2", "658": "THOR 100",
    "84": "DOMINOEX 4", "85": "DOMINOEX 5", "86": "DOMINOEX 8", "87": "DOMINOEX 11", "88": "DOMINOEX 16", "90": "DOMINOEX 22",
    "1171": "IFKP", "263": "EOT",
}

RSID_PRESETS = tuple(RSID_NAMES.keys())

MODE_TO_RSID = {
    "PSK31": 1, "CW": 26, "AX25": 35, "RTTY": 39, "SSTV": 81, "HELL": 104,
    "OLIVIA": 69, "CONTESTIA": 49, "MFSK": 57,
    "THOR": 143, "DOMINOEX": 86,
    "IFKP": 1171,
}
  
ST_RE = re.compile(    
    r"\[ST\]\s+state=(\d+)"    
    r"(?:\s+mode=(\S+))?"  
    r"(?:\s+freq=(\d+))?"  
    r"(?:\s+wait=(\d{2}:\d{2}))?"
    r"(?:\s+sym=(\d+)/(\d+))?"  
    r"(?:\s+ch=U\+([0-9A-Fa-f]{4}))?"  
)  
  
STATE_NAMES = {  
    0: "INIT", 1: "SELF_TEST", 2: "IDLE", 3: "WAIT_WINDOW",  
    4: "WAIT_GPS", 5: "WAIT_SENS", 6: "TX_PREPARE", 7: "TX_ACTIVE",  
    8: "TX_STOP", 9: "ERROR", 10: "RECOVERY",  
}  
  
  
# ----------------------------------------------------------------------------  
# Serial reader/writer — потоки, общение с GUI через очереди  
# ----------------------------------------------------------------------------  
class SerialWorker(threading.Thread):  
    """Читает COM -> ui_q; пишет tx_q -> COM. Переживает обрывы (RENUM)."""  
  
    def __init__(self, ui_q, tx_q):  
        super().__init__(daemon=True)  
        self.ui_q = ui_q  
        self.tx_q = tx_q  
        self.port_name = None  
        self._want_conn = False
        self._stop_event = threading.Event()  
        self._ser = None  
        self._lock = threading.Lock()  
  
    def set_port(self, name):    
        with self._lock:    
            self.port_name = name    
            self._want_conn = bool(name)
        self._close()    
    
    def disconnect(self):      
        """Отключить и не переподключаться — сбросить имя порта."""      
        with self._lock:      
            self.port_name = None      
            self._want_conn = False
        self._close()      
        self.ui_q.put(("disc", ""))   # GUI: кнопка «Подключить», OFFLINE, стоп heartbeat    
  
    def stop(self):  
        self._stop_event.set()  
        self._close()  
  
    def _close(self):  
        with self._lock:  
            if self._ser:  
                try:  
                    self._ser.close()  
                except Exception:  
                    pass  
                self._ser = None  
  
    def run(self):  
        buf = b""  
        while not self._stop_event.is_set():  
            if serial is None:  
                self.ui_q.put(("sys", "pyserial не установлен: pip install pyserial"))  
                time.sleep(5)  
                continue  
  
            if self._ser is None:  
                with self._lock:
                    port = self.port_name if self._want_conn else None
                if not port:  
                    time.sleep(0.2)  
                    continue  
                try:  
                    ser = serial.Serial()
                    ser.port = port
                    ser.baudrate = BAUD
                    ser.timeout = READ_TIMEOUT
                    ser.write_timeout = 0.5
                    ser.xonxoff = False
                    ser.rtscts = False
                    ser.dsrdtr = False
                    ser.dtr = True
                    ser.rts = True
                    ser.open()
                    with self._lock:
                        if not self._want_conn or self.port_name != port:
                            try: ser.close()
                            except Exception: pass
                            continue
                        self._ser = ser
                    self.ui_q.put(("sys", f"порт {port} открыт"))  
                    self.ui_q.put(("conn", port))  
                except Exception as e:  
                    if self._want_conn:
                        self.ui_q.put(("sys", f"порт {port}: {e}; повтор через {RECONNECT_S}с"))  
                        time.sleep(RECONNECT_S)  
                    continue  
  
            # --- TX: забираем команды из очереди ---  
            try:  
                while True:  
                    cmd = self.tx_q.get_nowait()  
                    self._ser.write(cmd.encode("utf-8") + b"\r\n")  
            except queue.Empty:  
                pass  
            except Exception as e:  
                self.ui_q.put(("sys", f"ошибка записи: {e}; переподключение"))  
                self._close()  
                self.ui_q.put(("disc", ""))  
                continue  
  
            # --- RX: читаем до 1024 байт с коротким таймаутом 20 мс (без flush-блокировок) ---  
            try:  
                chunk = self._ser.read(1024)  
            except Exception as e:  
                self.ui_q.put(("sys", f"обрыв порта: {e}; переподключение"))  
                self._close()  
                self.ui_q.put(("disc", ""))  
                continue  
  
            if chunk:  
                buf += chunk  
                while b"\n" in buf:  
                    line, buf = buf.split(b"\n", 1)  
                    text = line.decode("utf-8", errors="replace").rstrip("\r")  
                    if text:  
                        self.ui_q.put(("rx", text))  
            else:  
                time.sleep(0.005)  

  
  
# ----------------------------------------------------------------------------  
# GUI  
# ----------------------------------------------------------------------------  
class BeaconPanel(tk.Tk):  
  
    def __init__(self):  
        super().__init__()  
        self.title("RP2040 Beacon Panel")  
        self.geometry("640x480")                     # размеры окна
        self.minsize(640, 480)   # ниже — панели начнут обрезаться  
  
        self.ui_q = queue.Queue()  
        self.tx_q = queue.Queue()  
        self.worker = SerialWorker(self.ui_q, self.tx_q)  
        self.worker.start()  
  
        self._build_ui()    
        self._last_pong = None   # время последнего PONG (None — порт закрыт)    
        self._hb_job = None      # after-идентификатор heartbeat-цикла    
        self._flash_job = None   # after-идентификатор вспышки лампы    
        self._lamp_color = "gray"  # текущий «базовый» цвет лампы      
        self._st_state = None      # последнее state из [ST] — для цвета вспышки        
        self._prog_job = None      # after-идентификатор интерполяции бара    
        self._prog_frac = 0.0      # дробная часть позиции бара (символы)    
        self._prog_idx = 0         # последний подтверждённый [ST] индекс    
        self._prog_total = 0    
        self._prog_sym_ms = 0.0    # длительность символа, мс (RTTY)      
        self._stmon_on = False     # STMON: телеметрия [ST] вкл/выкл
        self._rev_on = False       # GREV: глобальное зеркалирование тонов (LSB)
        self._tx_loop_on = False   # TXLOOP: бесконечный повтор передаваемого кадра
        self._last_loop_cmd = None # последняя команда для циклического повтора
        self._loop_seen_tx = False # флаг: посылка уже вошла в TX_ACTIVE (state=7)
        self._beacon_freq = None   # последняя известная частота [FREQ_PANEL] маяка
        self._pending_gtx = None   # отложенная команда основной моды после RSID
        self._rsid_seen_tx = False # флаг: RSID уже вошёл в TX_ACTIVE (state=7)
        self._pending_job = None   # after-таймер паузы между RSID и модой
        self._probe_ports = []     # очередь портов для автопоиска маяка
        self._probing = False      # активен режим проверки порта на ответ PONG
        self._probe_job = None     # таймер ожидания ответа от проверяемого порта
        self._tx_reading = False   # идёт чтение TX.TXT по GTXREAD
        self._tx_read_lines = []   # накопленные строки TX.TXT
        self._sched_win = None     # ссылка на окно редактора расписания
        self._set_reading = False          # идёт чтение SET.TXT по GSETREAD
        self._set_request_pending = False  # защита от повторного запуска GSETREAD
        self._set_read_lines = []          # накопленные строки SET.TXT
        self._set_win = None               # ссылка на окно настроек пинов SET.TXT
        self._read_deadline = 0.0          # скользящий дедлайн получения данных
        self._pending_key_freq = None      # отложенная запись [KEY_FREQ] в SET.TXT
        self._cmd_history = []             # история введённых вручную команд (стрелки Вверх/Вниз)
        self._cmd_hist_idx = 0             # текущий индекс в истории
        self._install_global_clipboard()
        self.after(50, self._drain_queue)        
 
        self.protocol("WM_DELETE_WINDOW", self._on_close)  

    def _install_global_clipboard(self):
        """Включает Ctrl+C/V/X/A (в любой раскладке) и ПКМ-меню во всех полях всех окон."""
        def _on_key(e):
            if not (e.state & 0x4):
                return
            w = e.widget
            if e.keycode == 65:  # Ctrl+A
                try:
                    w.selection_range(0, "end")
                    w.icursor("end")
                except Exception:
                    pass
                return "break"
            ev = {86: "<<Paste>>", 67: "<<Copy>>", 88: "<<Cut>>"}.get(e.keycode)
            if ev:
                try:
                    w.event_generate(ev)
                except Exception:
                    pass
                return "break"

        def _on_rmb(e):
            w = e.widget
            try:
                w.focus_set()
            except Exception:
                pass
            menu = tk.Menu(w, tearoff=0)
            menu.add_command(label="Вырезать",   command=lambda: w.event_generate("<<Cut>>"))
            menu.add_command(label="Копировать", command=lambda: w.event_generate("<<Copy>>"))
            menu.add_command(label="Вставить",   command=lambda: w.event_generate("<<Paste>>"))
            menu.add_separator()
            menu.add_command(label="Выделить всё", command=lambda: (w.selection_range(0, "end"), w.icursor("end")))
            menu.tk_popup(e.x_root, e.y_root)

        for cls in ("TEntry", "Entry", "TCombobox"):
            self.bind_class(cls, "<KeyPress>", _on_key, add="+")
            self.bind_class(cls, "<Button-3>", _on_rmb, add="+")
  
    # --- виджеты -----------------------------------------------------------  
    def _build_ui(self):  
        top = ttk.Frame(self)  
        top.pack(fill="x", padx=6, pady=4)  
  
        ttk.Label(top, text="Порт:").pack(side="left")  
        self.port_var = tk.StringVar()  
        self.port_box = ttk.Combobox(top, textvariable=self.port_var, width=12)  
        self.port_box.pack(side="left", padx=4)  
        self.conn_btn = ttk.Button(top, text="Подключить", command=self._connect)  
        self.conn_btn.pack(side="left", padx=4)  
        ttk.Button(top, text="Обновить", command=self._refresh_ports).pack(side="left")    
        ttk.Button(top, text="Очистить лог", command=self._log_clear).pack(side="left", padx=4)  
        ttk.Button(top, text="Копировать", command=self._log_copy_all).pack(side="left", padx=4)  
        self._refresh_ports()  
        # автоподключение: если порт один — берём его; если несколько — первый  
        self.after(500, self._auto_connect)  
  
        # статус-бар — pack ДО лога: при сжатии окна лог ужимается первым    
        self.status_var = tk.StringVar(value=" нет соединения")
        ttk.Label(self, textvariable=self.status_var, relief="sunken",      
                  anchor="w", font=("Consolas", 10),  
                  padding=(6, 0)).pack(fill="x", side="bottom")      
  
        # лог-чат — создаём здесь, pack — в конце _build_ui (последним)      
        self.log = scrolledtext.ScrolledText(self, wrap="word",        
                                           font=("Consolas", 10))        
        # read-only без state="disabled": выделение работает,  
        # ввод блокируем; Ctrl-комбинации — по keycode (любая раскладка)  
        def _log_readonly(e):  
            if e.state & 0x4:                      # Ctrl зажат  
                if e.keycode == 67:                # Ctrl+C — копировать выделенное  
                    self.log.event_generate("<<Copy>>")  
                elif e.keycode == 65:              # Ctrl+A — выделить всё  
                    self.log.tag_add("sel", "1.0", "end-1c")  
                return "break"  
            return "break"  
        self.log.bind("<Key>", _log_readonly)  
        self.log.tag_config("sys", foreground="gray")  
        self.log.tag_config("tx", foreground="blue")  
        self.log.tag_config("st", foreground="darkgreen")  
        # Ctrl+A — выделить всё; по keycode (A=65) — работает в любой раскладке    
        self.log.bind("<Control-a>", self._log_select_all)    
        self.log.bind("<Control-A>", self._log_select_all)    
        def _log_ctrl_key(e):    
            if (e.state & 0x4) and e.keycode == 65:   # Ctrl + физическая A    
                return self._log_select_all()    
        self.log.bind("<KeyPress>", _log_ctrl_key, add="+")    
        # ПКМ — контекстное меню  
        menu = tk.Menu(self.log, tearoff=0)    
        menu.add_command(label="Копировать",  
                         command=lambda: self.log.event_generate("<<Copy>>"))  
        menu.add_command(label="Копировать всё", command=self._log_copy_all)    
        menu.add_command(label="Очистить", command=self._log_clear)    
        self.log.bind("<Button-3>",  
                      lambda e: menu.tk_popup(e.x_root, e.y_root))  
  
        # рамка состояния: лампа + mode/freq/sym + прогресс + кнопки команд  
        st = ttk.LabelFrame(self, text="Состояние")  
        st.pack(fill="x", padx=6, pady=2)  
  
        row1 = ttk.Frame(st)  
        row1.pack(fill="x", padx=4, pady=2)  
        self.lamp = tk.Canvas(row1, width=20, height=20, highlightthickness=0)    
        self.lamp.pack(side="left", padx=(2, 6))    
        self._lamp_id = self.lamp.create_oval(2, 2, 18, 18, fill="gray", outline="")    
        self.lamp_var = tk.StringVar(value="OFFLINE")  
        ttk.Label(row1, textvariable=self.lamp_var,  
                  font=("Segoe UI", 10, "bold")).pack(side="left")  
        self.st_info_var = tk.StringVar(value="")  
        ttk.Label(row1, textvariable=self.st_info_var,  
                  font=("Consolas", 10)).pack(side="left", padx=12)  

        self.sys_aprs_btn = ttk.Button(row1, text="АПРС", width=6,
                                       command=lambda: self._set_sysmode("APRS"))
        self.sys_aprs_btn.pack(side="right", padx=2)
        self.sys_cw_btn = ttk.Button(row1, text="ТЛГ", width=5,
                                     command=lambda: self._set_sysmode("CW"))
        self.sys_cw_btn.pack(side="right", padx=2)
        self.sys_bcn_btn = ttk.Button(row1, text="МАЯК*", width=6,
                                      command=lambda: self._set_sysmode("BEACON"))
        self.sys_bcn_btn.pack(side="right", padx=2)
        ttk.Label(row1, text="Режим:", font=("Segoe UI", 9)).pack(side="right", padx=(0, 4))
  
        self.prog = ttk.Progressbar(st, mode="determinate", maximum=100)  
        self.prog.pack(fill="x", padx=4, pady=2)  
  
        row3 = ttk.Frame(st)  
        row3.pack(fill="x", padx=4, pady=2)  
        for label, cmd in (("SCHED", "SCHED"), ("STATS", "STATS"),        
                           ("DEVICES", "SCAN")):        
            ttk.Button(row3, text=label, width=8,        
                       command=lambda c=cmd: self._send(c)).pack(side="left", padx=2)        
        self.txloop_btn = ttk.Button(row3, text="TXLOOP", width=10,
                                     command=self._toggle_txloop)
        self.txloop_btn.pack(side="left", padx=2)
     
        ttk.Button(row3, text="TX.TXT", width=7,
                   command=self._open_sched_editor).pack(side="left", padx=2)
        ttk.Button(row3, text="SET.TXT", width=8,
                   command=self._open_set_editor).pack(side="left", padx=2)
        ttk.Button(row3, text="Картинка", width=9,
                   command=self._open_pic_editor).pack(side="left", padx=2)

        # TIME — синхронизация RTC платы с часами ПК (SETTIME)  
        ttk.Button(row3, text="SETTIME", width=8,  
                   command=self._sync_time).pack(side="left", padx=2)  
        # REV — глобальное зеркалирование тонов (GREV): «REV*» = включено (LSB)    
        self.rev_btn = ttk.Button(row3, text="REV", width=6,    
                                  command=self._toggle_rev)    
        self.rev_btn.pack(side="left", padx=2)    
        ttk.Button(row3, text="HELP", width=7,  
                   command=lambda: self._send("HELP")).pack(side="right", padx=2)  
  
        # окно передаваемого текста — накапливает ch=U+XXXX из [ST]    
        txf = ttk.LabelFrame(self, text="Передаётся")    
        txf.pack(fill="x", padx=6, pady=2)  
        self.tx_text_var = tk.StringVar(value="")  
        ttk.Label(txf, textvariable=self.tx_text_var,  
                  font=("Consolas", 14), anchor="w").pack(fill="x", padx=4)  
        self._tx_chars = []          # накопленные символы текущей посылки      
        self._last_idx = None        # последний обработанный sym-индекс      
    
        # панель передачи (фиксированная сетка: 2 строки управления + строка текста)
        tx = ttk.LabelFrame(self, text="Передача (GTX)")    
        tx.pack(fill="x", padx=6, pady=4)  
  
        # --- Строка 0: Мода | Частота | Чекбокс RSID ---
        ttk.Label(tx, text="Мода:").grid(row=0, column=0, sticky="w", padx=(4, 2), pady=(2, 2))    
        self.mode_var = tk.StringVar(value="CW")    
        self.mode_box = ttk.Combobox(tx, textvariable=self.mode_var,    
                                     values=MODES, width=17, state="readonly")    
        self.mode_box.grid(row=0, column=1, padx=(2, 10), pady=(2, 2), sticky="w")    
        self.mode_box.bind("<<ComboboxSelected>>", self._on_mode)    
    
        ttk.Label(tx, text="Частота, Гц:").grid(row=0, column=2, sticky="w", pady=(2, 2))    
        freq_fr = ttk.Frame(tx)
        freq_fr.grid(row=0, column=3, padx=(2, 8), pady=(2, 2), sticky="w")
        self.freq_var = tk.StringVar(value="14065000")    
        self.freq_ent = ttk.Entry(freq_fr, textvariable=self.freq_var, width=11)    
        self.freq_ent.pack(side="left")    
        self._entry_menu(self.freq_ent)    
        ttk.Button(freq_fr, text="→ Ключ", width=9, command=self._set_key_freq_from_main).pack(side="left", padx=(4, 0))

        self.use_rsid_var = tk.BooleanVar(value=False)
        self.use_rsid_chk = ttk.Checkbutton(tx, text="RSID", variable=self.use_rsid_var)
        self.use_rsid_chk.grid(row=0, column=4, columnspan=2, padx=(2, 4), pady=(2, 2), sticky="w")
    
        # --- Строка 1: Параметры выбранной моды (постоянная сетка без сдвигов) ---
        self.param_lbl = ttk.Label(tx, text="WPM:")
        self.param_lbl.grid(row=1, column=0, sticky="w", padx=(4, 2), pady=(2, 4))        
        self.param_var = tk.StringVar(value="20")
        self.param_ent = ttk.Combobox(tx, textvariable=self.param_var, width=17)
        self.param_ent.grid(row=1, column=1, padx=(2, 10), pady=(2, 4), sticky="w")
        self._entry_menu(self.param_ent)

        # подсказка RSID (или «Параметры: по умолчанию» для безпараметровых мод)
        self.param_tip_lbl = ttk.Label(tx, text="", foreground="gray")      
        self.param_tip_lbl.grid(row=1, column=2, columnspan=4, sticky="w", pady=(2, 4))      
        self.param_ent.bind("<<ComboboxSelected>>", self._on_param)      
        self.param_ent.bind("<KeyRelease>", self._on_param)      
    
        # доп. параметры RTTY (разнос и чекбокс инверсии mark/space)
        self.rtty_shift_lbl = ttk.Label(tx, text="Разнос, Гц:")        
        self.rtty_shift_var = tk.StringVar(value="170")      
        self.rtty_inv_var   = tk.BooleanVar(value=False)
        self.rtty_shift_ent = ttk.Entry(tx, textvariable=self.rtty_shift_var, width=6)        
        self._entry_menu(self.rtty_shift_ent)        
        self.rtty_inv_chk = ttk.Checkbutton(tx, text="Инверсия",      
                                          variable=self.rtty_inv_var)      

        # выбор слота картинки для SSTV (#0 = своя PIC_00.BMP, #1..#3 = штатные)
        self.sstv_slot_lbl = ttk.Label(tx, text="Картинка:")
        self.sstv_slot_var = tk.StringVar(value="Слот #0 (Своя)")
        self.sstv_slot_cb  = ttk.Combobox(
            tx, textvariable=self.sstv_slot_var, width=15, state="readonly",
            values=("Слот #0 (Своя)", "Слот #1 (Вышка)", "Слот #2 (Спутник)", "Слот #3 (Яги)"),
        )

        # параметры WHELL (шрифт, шаг пикселей по частоте, длительность пикселя)
        self.whell_font_lbl = ttk.Label(tx, text="Шрифт:")
        self.whell_font_var = tk.StringVar(value="7×14 (тонкий)")
        self.whell_font_cb  = ttk.Combobox(
            tx, textvariable=self.whell_font_var, width=14, state="readonly",
            values=("7×14 (тонкий)", "16×24 (жирный)"),
        )
        self.whell_step_lbl = ttk.Label(tx, text="Шаг, Гц:")
        self.whell_step_var = tk.StringVar(value="50")
        self.whell_step_cb  = ttk.Combobox(
            tx, textvariable=self.whell_step_var, width=5, state="normal",
            values=("15", "20", "25", "35", "50", "75", "100"),
        )
        self.whell_ms_lbl = ttk.Label(tx, text="Пикс, мс:")
        self.whell_ms_var = tk.StringVar(value="50")
        self.whell_ms_cb  = ttk.Combobox(
            tx, textvariable=self.whell_ms_var, width=5, state="normal",
            values=("15", "20", "25", "35", "50", "75"),
        )

        # --- Строка 2: Текст и кнопки ---
        ttk.Label(tx, text="Текст:").grid(row=2, column=0, sticky="w", padx=(4, 2), pady=(2, 2))    
        self.text_var = tk.StringVar(value="--- TEST RU0AOG/B ---")  
        self.text_ent = ttk.Entry(tx, textvariable=self.text_var, width=20)          
        self.text_ent.grid(row=2, column=1, columnspan=3, sticky="we", padx=(2, 8), pady=(2, 2))               
        self._entry_menu(self.text_ent)      
      
        btn_fr = ttk.Frame(tx)    
        btn_fr.grid(row=2, column=4, columnspan=2, sticky="e", padx=4, pady=(2, 2))    
        ttk.Button(btn_fr, text="Передать", width=9, command=self._send_gtx).pack(side="left", padx=(0, 4))  
        self.stop_btn = ttk.Button(btn_fr, text="СТОП", width=6, command=self._stop_tx)  
        self.stop_btn.pack(side="left")  
  
        for c in range(0, 6):  
            tx.columnconfigure(c, weight=0)  
        tx.columnconfigure(0, minsize=78)
        tx.columnconfigure(3, weight=1)  

        # инициализировать строку 1 под начальную моду (CW)
        self._on_mode()

        # строка ручных команд  
        cmd = ttk.Frame(self)  
        cmd.pack(fill="x", padx=6, pady=4)  
        ttk.Label(cmd, text="Команда:").pack(side="left")  
        self.cmd_var = tk.StringVar()  
        self.cmd_ent = ttk.Entry(cmd, textvariable=self.cmd_var)  
        self.cmd_ent.pack(side="left", fill="x", expand=True, padx=4)  
        self.cmd_ent.bind("<Return>", lambda e: self._send(self.cmd_var.get(), from_entry=True))  
        self.cmd_ent.bind("<Up>", self._cmd_hist_up)
        self.cmd_ent.bind("<Down>", self._cmd_hist_down)
        self.cmd_ent.bind("<Double-Button-1>", lambda e: self.cmd_var.set(""))
        self._entry_menu(self.cmd_ent, allow_clear=True)  
        ttk.Button(cmd, text="Отправить",    
                   command=lambda: self._send(self.cmd_var.get(), from_entry=True)).pack(side="left")    
    
        # лог упаковываем ПОСЛЕДНИМ — при нехватке места сжимается первым    
        self.log.pack(fill="both", expand=True, padx=6, pady=4)    
  
    # --- логика ------------------------------------------------------------  
    def _refresh_ports(self):  
        raw_ports = [p.device for p in list_ports.comports()] if list_ports else []  
        ports = [p for p in raw_ports if p.upper() != "COM1"]  
        self.port_box["values"] = ports  
        if ports and self.port_var.get() not in ports:  
            self.port_var.set(ports[0])  
        elif not ports:  
            self.port_var.set("")  
  
    def _cancel_probe(self):
        self._probing = False
        self._probe_ports = []
        if self._probe_job:
            self.after_cancel(self._probe_job)
            self._probe_job = None

    def _restart_worker(self):
        """Корректно закрыть старый COM и дождаться завершения потока."""
        self._set_reading = False
        self._set_request_pending = False
        self._tx_reading = False

        old = self.worker
        if old is not None and old.is_alive():
            old.stop()
            old.join(timeout=2.0)
            if old.is_alive():
                self._log("!! старый SerialWorker не завершился; повторное открытие COM отменено", "sys")
                return False

        self.ui_q = queue.Queue()
        self.tx_q = queue.Queue()
        self.worker = SerialWorker(self.ui_q, self.tx_q)
        self.worker.start()
        return True

    def _connect(self):    
        if self.conn_btn["text"] == "Подключить":    
            self._refresh_ports()
            port = self.port_var.get().strip()
            if not port or port.upper() == "COM1":
                self._log("подключение к COM1 запрещено или порт не выбран", "sys")
                return
            if not self._restart_worker():
                return
            self.conn_btn.config(text="Отключить")
            self.status_var.set(f" подключение к {port}...")
            self.worker.set_port(port)    
        else:    
            self._cancel_probe()
            self.worker.disconnect()
            self._restart_worker()
            self.conn_btn.config(text="Подключить")
            self.status_var.set(" нет соединения")
            self._set_lamp("#808080", "OFFLINE")
            self._refresh_ports()

    def _auto_connect(self):  
        if self.conn_btn["text"] == "Отключить":  
            return                      # уже подключены  
        self._refresh_ports()
        ports = list(self.port_box["values"])  
        if not ports:  
            self._log("автоподключение: подходящие COM-порты (кроме COM1) не найдены", "sys")  
            return  
        self._probe_ports = ports
        self._probing = True
        self._probe_next_port()

    def _probe_next_port(self):
        if self._probe_job:
            self.after_cancel(self._probe_job)
            self._probe_job = None
        if not self._probing:
            return
        if not self._probe_ports:
            self._probing = False
            self._log("автопоиск: маяк RP2040_CW_Beacon не ответил ни на одном порту", "sys")
            self.worker.disconnect()
            return
        port = self._probe_ports.pop(0)
        self.port_var.set(port)
        self._log(f"автопоиск: проверка порта {port}...", "sys")
        self.worker.set_port(port)
        # Ждём валидный ответ (PONG / [ST] / баннер) в течение 2.0 с
        self._probe_job = self.after(2000, self._on_probe_timeout)

    def _on_probe_timeout(self):
        self._probe_job = None
        if not self._probing:
            return
        cur = self.port_var.get()
        self._log(f"автопоиск: {cur} не ответил за 2.0 с, пробуем следующий...", "sys")
        self._probe_next_port()

    def _rtty_rsid_code(self):
        """Определить код RSID по скорости RTTY (39=45.45, 40=50, 41=75, 0=нет в таблице)."""
        raw = self.param_var.get().strip().replace(",", ".")
        try:
            b = round(float(raw or 45.45), 2)
        except ValueError:
            b = 45.45
        if abs(b - 45.45) < 0.5:
            return 39
        if abs(b - 50.0) < 0.5:
            return 40
        if abs(b - 75.0) < 0.5:
            return 41
        return 0

    def _on_param(self, _=None):    
        """Показать расшифровку RSID (для моды RSID и при выборе скорости RTTY/подмоды)."""    
        mode = self.mode_var.get()
        if mode == "RSID":    
            code = self.param_var.get().strip()    
            self.param_tip_lbl.config(text=RSID_NAMES.get(code, ""))    
        elif mode in SUBMODE_MAP:
            sub_entry = SUBMODE_MAP[mode].get(self.param_var.get().strip())
            rc = sub_entry[1] if sub_entry else 0
            self.use_rsid_chk.config(state="normal" if rc > 0 else "disabled")
            if rc == 0:
                self.use_rsid_var.set(False)
        elif mode == "RTTY":
            rc = self._rtty_rsid_code()
            raw = self.param_var.get().strip().replace(",", ".")
            try:
                b = float(raw or 45.45)
            except ValueError:
                b = 45.45
            cur_sh = self.rtty_shift_var.get().strip()
            if cur_sh in ("170", "850", ""):
                self.rtty_shift_var.set("850" if b >= 75.0 else "170")
            self.use_rsid_chk.config(state="normal" if rc > 0 else "disabled")
            if rc == 0:
                self.use_rsid_var.set(False)

    def _on_mode(self, _=None):    
        mode = self.mode_var.get()  
        hint = PARAM_HINT.get(mode, "")    

        # чекбокс RSID доступен только для мод, у которых есть код RSID (и не для самой RSID)
        has_rsid = (mode in MODE_TO_RSID)
        self.use_rsid_chk.config(state="normal" if has_rsid else "disabled")
        if not has_rsid:
            self.use_rsid_var.set(False)

        self.sstv_slot_lbl.grid_remove()
        self.sstv_slot_cb.grid_remove()
        for w in (self.whell_font_lbl, self.whell_font_cb,
                  self.whell_step_lbl, self.whell_step_cb,
                  self.whell_ms_lbl, self.whell_ms_cb):
            w.grid_remove()

        if mode == "RTTY":          
            self.param_lbl.grid(row=1, column=0, sticky="w", padx=(4, 2), pady=(2, 4))
            self.param_lbl.config(text="Бод:")
            self.param_ent.grid(row=1, column=1, padx=(2, 10), pady=(2, 4), sticky="w")
            self.param_ent.config(width=17, state="normal",          
                                  values=("45.45", "50", "75", "100", "110", "150", "300"))            
            self.param_var.set("45.45")
            self.rtty_shift_var.set("170")
            self.param_tip_lbl.grid_remove()
            self.rtty_shift_lbl.grid(row=1, column=2, sticky="w", pady=(2, 4))          
            self.rtty_shift_ent.grid(row=1, column=3, padx=(2, 8), pady=(2, 4), sticky="w")          
            self.rtty_inv_chk.grid(row=1, column=4, columnspan=2, padx=(2, 0), pady=(2, 4), sticky="w")          
            self._on_param()
      
        elif mode in SUBMODE_MAP:
            self.rtty_shift_lbl.grid_remove()
            self.rtty_shift_ent.grid_remove()
            self.rtty_inv_chk.grid_remove()
            self.param_lbl.grid(row=1, column=0, sticky="w", padx=(4, 2), pady=(2, 4))
            self.param_lbl.config(text=hint + ":")
            self.param_ent.grid(row=1, column=1, padx=(2, 10), pady=(2, 4), sticky="w")
            opts = tuple(SUBMODE_MAP[mode].keys())
            self.param_ent.config(width=22, state="readonly", values=opts)
            self.param_var.set(SUBMODE_DEFAULTS[mode])
            if mode == "SSTV":
                self.param_tip_lbl.grid_remove()
                self.sstv_slot_lbl.grid(row=1, column=2, sticky="w", pady=(2, 4))
                self.sstv_slot_cb.grid(row=1, column=3, columnspan=3, padx=(2, 4), pady=(2, 4), sticky="w")
            else:
                self.param_tip_lbl.config(text="выбор подрежима")
                self.param_tip_lbl.grid(row=1, column=2, columnspan=4, sticky="w", pady=(2, 4))
            self._on_param()
        elif hint:                
            self.rtty_shift_lbl.grid_remove()  
            self.rtty_shift_ent.grid_remove()            
            self.rtty_inv_chk.grid_remove()            
            self.param_lbl.grid(row=1, column=0, sticky="w", padx=(4, 2), pady=(2, 4))
            self.param_lbl.config(text=hint + ":")
            self.param_ent.grid(row=1, column=1, padx=(2, 10), pady=(2, 4), sticky="w")
            self.param_ent.config(width=17, state="normal", values=(
                CW_WPM_PRESETS if mode == "CW" else
                RSID_PRESETS if mode == "RSID" else ()))
            self.param_var.set({"CW": "20", "RSID": "143"}.get(mode, ""))
            if mode == "RSID":    
                self.param_tip_lbl.grid(row=1, column=2, columnspan=4, sticky="w", pady=(2, 4))    
                self._on_param()    
            else:    
                self.param_tip_lbl.config(text="скорость (5..40 WPM)")
                self.param_tip_lbl.grid(row=1, column=2, columnspan=4, sticky="w", pady=(2, 4))
        elif mode == "WHELL":
            self.rtty_shift_lbl.grid_remove()
            self.rtty_shift_ent.grid_remove()
            self.rtty_inv_chk.grid_remove()
            self.param_lbl.grid_remove()
            self.param_ent.grid_remove()
            self.param_tip_lbl.grid_remove()
            self.whell_font_lbl.grid(row=1, column=0, sticky="w", padx=(4, 2), pady=(2, 4))
            self.whell_font_cb.grid(row=1, column=1, padx=(2, 8), pady=(2, 4), sticky="w")
            self.whell_step_lbl.grid(row=1, column=2, sticky="w", pady=(2, 4))
            self.whell_step_cb.grid(row=1, column=3, padx=(2, 8), pady=(2, 4), sticky="w")
            self.whell_ms_lbl.grid(row=1, column=4, sticky="w", pady=(2, 4))
            self.whell_ms_cb.grid(row=1, column=5, padx=(2, 4), pady=(2, 4), sticky="w")
        else:
            # безпараметровая мода: оставляем строку 1 видимой с подписью-заглушкой
            self.rtty_shift_lbl.grid_remove()  
            self.rtty_shift_ent.grid_remove()            
            self.rtty_inv_chk.grid_remove()            
            self.param_lbl.grid_remove()
            self.param_ent.grid_remove()
            self.param_tip_lbl.config(text="Параметры: по умолчанию")
            self.param_tip_lbl.grid(row=1, column=0, columnspan=6, sticky="w", padx=(4, 2), pady=(2, 4))

    def _toggle_stmon(self):      
        self._stmon_on = not self._stmon_on      
        self._send("STMON 1" if self._stmon_on else "STMON 0")      
        self.stmon_btn.config(text="STMON*" if self._stmon_on else "STMON")      

    def _toggle_rev(self):      
        self._rev_on = not self._rev_on      
        self._send("GREV 1" if self._rev_on else "GREV 0")      
        self.rev_btn.config(text="REV*" if self._rev_on else "REV")      

    def _update_sysmode_btns(self, mode_name):
        self._cur_sysmode = mode_name
        self.sys_bcn_btn.config(text="МАЯК*" if mode_name == "BEACON" else "МАЯК")
        self.sys_cw_btn.config(text="ТЛГ*" if mode_name == "CW" else "ТЛГ")
        self.sys_aprs_btn.config(text="АПРС*" if mode_name == "APRS" else "АПРС")

    def _set_sysmode(self, target):
        if target == "APRS":
            if self.conn_btn["text"] != "Отключить":
                self._log("!! Для входа в режим АПРС сначала подключите маяк", "sys")
                return
            self._update_sysmode_btns("APRS")
            self._send("SYSMODE APRS")
            # Через 300 мс освобождаем COM-порт для внешней APRS-программы (PinPoint APRS / YAAC)
            self.after(300, self._release_port_for_aprs)
            return

        # Возврат в МАЯК или ТЛГ: если порт был освобождён под АПРС — открываем заново и шлём KISS exit
        if self.conn_btn["text"] == "Подключить" and self.port_var.get().strip():
            self._connect()
            def _finish_exit():
                if getattr(self, "_cur_sysmode", None) == "APRS" and self.worker and self.worker._ser:
                    try:
                        self.worker._ser.write(b"\xC0\xFF\xC0\r\n")
                    except Exception:
                        pass
                self._send(f"SYSMODE {target}")
                self._send("STMON 1")
                self._send("SYSMODE")
            self.after(500, _finish_exit)
            return

        # Нижний блок: обычный переход МАЯК <-> ТЛГ (шлём KISS exit только если выходим из APRS)
        if getattr(self, "_cur_sysmode", None) == "APRS" and self.worker and self.worker._ser:
            try:
                self.worker._ser.write(b"\xC0\xFF\xC0\r\n")
            except Exception:
                pass
        self._send(f"SYSMODE {target}")
        self._send("STMON 1")
        self._send("SYSMODE")

    def _release_port_for_aprs(self):
        if self.conn_btn["text"] == "Отключить":
            self._cancel_probe()
            self.worker.disconnect()
            self._restart_worker()
            self.conn_btn.config(text="Подключить")
            self._set_lamp("#00bfff", "APRS KISS")
            self.st_info_var.set("COM освобождён для APRS")
            self.status_var.set(" режим АПРС (KISS TNC) — порт свободен для APRS-программы")
            self._log("Режим АПРС (KISS TNC): COM-порт освобождён. Для возврата нажмите «МАЯК» или «ТЛГ».", "sys")

    def _toggle_txloop(self):
        self._tx_loop_on = not self._tx_loop_on
        self.txloop_btn.config(text="TXLOOP*" if self._tx_loop_on else "TXLOOP")
        if not self._tx_loop_on:
            self._last_loop_cmd = None
            self._loop_seen_tx = False
  
    def _sync_time(self):  
        """TIME: записать в RTC платы время ПК.  
        SETTIME YYYY-MM-DD HH:MM:SS DOW; DOW 1=Пн..7=Вс = isoweekday()."""  
        import datetime  
        now = datetime.datetime.now()  
        self._send(now.strftime("SETTIME %Y-%m-%d %H:%M:%S ") + str(now.isoweekday()))  

    def _send(self, cmd, from_entry=False):  
        cmd = (cmd or "").strip()  
        if not cmd:  
            return  
        if from_entry:
            if not self._cmd_history or self._cmd_history[-1] != cmd:
                self._cmd_history.append(cmd)
                if len(self._cmd_history) > 100:
                    self._cmd_history.pop(0)
            self._cmd_hist_idx = len(self._cmd_history)
        self.tx_q.put(cmd)    
        if cmd != "PING":                   # heartbeat — не засорять лог    
            self._log(">> " + cmd, "tx")    
        self.cmd_var.set("")    

    def _cmd_hist_up(self, _=None):
        if not self._cmd_history:
            return "break"
        if self._cmd_hist_idx > 0:
            self._cmd_hist_idx -= 1
        self.cmd_var.set(self._cmd_history[self._cmd_hist_idx])
        self.cmd_ent.icursor("end")
        return "break"

    def _cmd_hist_down(self, _=None):
        if not self._cmd_history:
            return "break"
        if self._cmd_hist_idx < len(self._cmd_history) - 1:
            self._cmd_hist_idx += 1
            self.cmd_var.set(self._cmd_history[self._cmd_hist_idx])
            self.cmd_ent.icursor("end")
        else:
            self._cmd_hist_idx = len(self._cmd_history)
            self.cmd_var.set("")
        return "break"
  
    def _cancel_pending_gtx(self):
        self._pending_gtx = None
        self._rsid_seen_tx = False
        if self._pending_job:
            self.after_cancel(self._pending_job)
            self._pending_job = None

    def _stop_tx(self):
        self._cancel_pending_gtx()
        self._last_loop_cmd = None
        self._loop_seen_tx = False
        if self._tx_loop_on:
            self._tx_loop_on = False
            self.txloop_btn.config(text="TXLOOP")
        self._send("TXSTOP")

    def _set_key_freq_from_main(self):
        freq = self.freq_var.get().strip()
        if not freq.isdigit() or not (8000 <= int(freq) <= 256000000):
            self._log("!! Частота ключа должна быть от 8000 до 256000000 Гц", "sys")
            return
        if self.conn_btn["text"] != "Отключить":
            self._log("!! Маяк не подключён", "sys")
            return
        if self._set_win and self._set_win.winfo_exists() and "KEY_FREQ" in self._set_win.vars:
            self._set_win.vars["KEY_FREQ"].set(freq)
            self._set_win._write_to_beacon()
            self._log(f"Частота ключа [KEY_FREQ]={freq} Гц записана", "sys")
            return
        self._pending_key_freq = freq
        self._request_set_read()

    def _apply_key_freq_to_lines(self, lines, freq_str):
        out = []
        found = False
        for line in lines:
            s = line.strip()
            if s.startswith(";SYS_USED="):
                continue
            if re.match(r"^\[KEY_FREQ\]\s*=", s, re.I):
                out.append(f"[KEY_FREQ]={freq_str}")
                found = True
            else:
                out.append(line)
        if not found:
            out.append(f"[KEY_FREQ]={freq_str}")
        self.tx_q.put("GSETWRITE")
        self.tx_q.put("<<SET_BEGIN>>")
        for ln in out:
            self.tx_q.put(ln)
        self.tx_q.put("<<SET_END>>")
        self._log(f">> GSETWRITE: [KEY_FREQ]={freq_str} Гц", "tx")

    def _send_gtx(self):  
        self._cancel_pending_gtx()
        mode = self.mode_var.get()  
        freq = self.freq_var.get().strip()  
        param = self.param_var.get().strip()  
        text = self.text_var.get()  
        if not freq.isdigit():  
            self._log("!! частота должна быть в Гц", "sys")  
            return  
        if freq != self._beacon_freq:  
            self._beacon_freq = freq  
            self._send(f"GFREQ {freq}")  
        if mode == "RTTY":  
            try:  
                baud = int(round(float(self.param_var.get().strip().replace(",", ".")) * 100))  
            except ValueError:  
                baud = 4545  
            try:    
                shift = abs(int(self.rtty_shift_var.get().strip()))    
            except ValueError:    
                shift = 170    
            if self.rtty_inv_var.get():    
                shift = -shift    
            main_cmd = f"RTTYTX {freq} {baud} {shift} {text}"
        else:
            parts = ["GTX", mode, freq]
            if mode in SUBMODE_MAP:
                sub_entry = SUBMODE_MAP[mode].get(param)
                if sub_entry:
                    parts.append(str(sub_entry[0]))
            elif mode == "WHELL":
                fid = 1 if self.whell_font_var.get().startswith("16") else 0
                try:
                    st_hz = max(5, min(500, int(float(self.whell_step_var.get()))))
                except ValueError:
                    st_hz = 50
                try:
                    px_ms = max(5, min(250, int(float(self.whell_ms_var.get()))))
                except ValueError:
                    px_ms = 50
                parts.append(str(fid * 100000 + st_hz * 100 + px_ms))
            elif PARAM_HINT.get(mode) and param:
                try:
                    param = str(int(float(param)))
                except ValueError:
                    param = ""
                if param:
                    parts.append(param)
            if mode == "SSTV":
                m_slot = re.search(r"#([0-3])", self.sstv_slot_var.get())
                slot_num = m_slot.group(1) if m_slot else "0"
                clean_txt = re.sub(r"^#[0-3]\s*", "", text or "").strip()
                parts.append(f"#{slot_num}" + (f" {clean_txt}" if clean_txt else ""))
            elif text:
                parts.append(text)
            main_cmd = " ".join(parts)

        # Если стоит галочка RSID — сначала шлём RSID-маркер, а main_cmd ставим в очередь
        rsid_code = 0
        if self.use_rsid_var.get() and mode in MODE_TO_RSID:
            rsid_code = MODE_TO_RSID[mode]
            if mode in SUBMODE_MAP:
                sub_entry = SUBMODE_MAP[mode].get(self.param_var.get().strip())
                if sub_entry:
                    rsid_code = sub_entry[1]
            elif mode == "RTTY":
                rsid_code = self._rtty_rsid_code()

        self._last_loop_cmd = main_cmd
        self._loop_seen_tx = False
        if rsid_code > 0:
            self._pending_gtx = main_cmd
            self._rsid_seen_tx = False
            self._send(f"GTX RSID {freq} {rsid_code}")
        else:
            self._send(main_cmd)
  
    def _drain_queue(self):
        """Неубиваемый планировщик обработки очереди Tkinter."""
        try:
            self._drain_queue_impl()
        except Exception:
            err = traceback.format_exc()
            try:
                print("[GUI QUEUE EXCEPTION]\n" + err, flush=True)
                self._log("!! Ошибка обработки очереди GUI:\n" + err.strip().splitlines()[-1], "sys")
            except Exception:
                pass
        finally:
            try:
                if self.winfo_exists():
                    self.after(50, self._drain_queue)
            except tk.TclError:
                pass

    def _drain_queue_impl(self):  
        try:  
            while True:  
                kind, text = self.ui_q.get_nowait()  
                if kind == "rx":  
                    stxt = text.strip()
                    # Heartbeat PONG и телеметрия [ST] обрабатываются всегда, не блокируясь чтением файлов
                    if stxt == "PONG":
                        if self._probing:
                            self._confirm_probed_port()
                        self._on_pong()
                        continue
                    if re.search(r">>\s*PING\s*$", text):
                        continue
                    ms = list(ST_RE.finditer(text))
                    if ms:
                        if self._probing:
                            self._confirm_probed_port()
                        for m in ms:
                            self._update_status(m)
                        if "wait=" not in text:
                            self._log(text, "st")
                        continue

                    if "<<TX_BEGIN>>" in stxt:
                        self._tx_reading = True
                        self._tx_read_lines = []
                        self._read_deadline = time.monotonic() + 5.0
                        continue
                    if "<<TX_END>>" in stxt and self._tx_reading:
                        self._tx_reading = False
                        if self._sched_win and self._sched_win.winfo_exists():
                            self._sched_win.load_raw_text("\n".join(self._tx_read_lines))
                        continue
                    if self._tx_reading:
                        self._tx_read_lines.append(text)
                        self._read_deadline = time.monotonic() + 5.0
                        continue

                    if "<<SET_BEGIN>>" in stxt:
                        self._set_request_pending = True
                        self._set_reading = True
                        self._set_read_lines = []
                        self._read_deadline = time.monotonic() + 5.0
                        continue
                    if "<<SET_END>>" in stxt and self._set_reading:
                        self._set_reading = False
                        self._set_request_pending = False
                        self._log(f"SET.TXT принят ({len(self._set_read_lines)} строк)", "sys")
                        if self._set_win and self._set_win.winfo_exists():
                            self._set_win.load_raw_text("\n".join(self._set_read_lines))
                        if self._pending_key_freq is not None:
                            kf = self._pending_key_freq
                            self._pending_key_freq = None
                            self._apply_key_freq_to_lines(self._set_read_lines, kf)
                        continue
                    if self._set_reading:
                        self._set_read_lines.append(text)
                        self._read_deadline = time.monotonic() + 5.0
                        continue
                    if re.search(r">>\s*PING\s*$", text):  
                        continue  
                    mver = re.search(r"RP2040_CW_Beacon\s+(\S+)\s+\((\d{4}-\d{2}-\d{2})\)", text)  
                    if mver:  
                        if self._probing:
                            self._confirm_probed_port()
                        self._fw_ver = f"v{mver.group(1)} ({mver.group(2)})"
                        if self.conn_btn["text"] == "Отключить":
                            self.title(f"RP2040 Beacon Panel {self._fw_ver} — by RU0AOG © 2026")
                    mrev = re.match(r"^GREV=([01])$", text.strip())  
                    if mrev:  
                        self._rev_on = (mrev.group(1) == "1")  
                        self.rev_btn.config(text="REV*" if self._rev_on else "REV")  
                    mfreq = re.match(r"^GFREQ=(\d+)$", text.strip())  
                    if mfreq:  
                        self._beacon_freq = mfreq.group(1)  
                        self.freq_var.set(self._beacon_freq)  
                    msys = re.match(r"^(?:OK:\s*)?SYSMODE=(BEACON|CW|APRS)\b", text.strip())
                    if msys:
                        self._update_sysmode_btns(msys.group(1))
                    self._log(text)  
                elif kind == "conn":
                    self.status_var.set(f" подключено: {text}")            
                    self.conn_btn.config(text="Отключить")      
                    self._port = text  
                    ver_part = f" {self._fw_ver}" if getattr(self, "_fw_ver", None) else ""
                    self.title(f"RP2040 Beacon Panel{ver_part} — by RU0AOG © 2026")
                    # дренируем накопленные PING — после реконнекта не уйдут пачкой  
                    while not self.tx_q.empty():  
                        try: self.tx_q.get_nowait()  
                        except queue.Empty: break  
                    self.tx_q.put("STMON 1")   # телеметрия — автоматически            
                    self._stmon_on = True    
                    self.tx_q.put("GREV")      # запросить текущее состояние [REVERSE] из SET.TXT  
                    self.tx_q.put("GFREQ")     # запросить сохранённую частоту [FREQ_PANEL] из SET.TXT  
                    self.tx_q.put("SYSMODE")   # запросить текущий системный режим (BEACON / CW / APRS)
                    self._set_reading = False
                    self._set_request_pending = False
                    self._tx_reading = False
                    if self._set_win and self._set_win.winfo_exists():
                        self.after(600, lambda: self._set_win._read_from_beacon()
                                   if (self._set_win and self._set_win.winfo_exists()) else None)
                    if self._probing:
                        # Во время автопоиска сразу шлём PING для быстрой проверки ответа
                        self._set_lamp("#ffee00", "PROBING")
                        self.st_info_var.set("проверка...")
                        self.tx_q.put("PING")
                    else:
                        self._set_lamp("#00dd00", "READY")    
                        self.st_info_var.set("IDLE")        
                    # heartbeat: grace-период до первого PONG, запуск цикла    
                    self._last_pong = time.monotonic()    
                    if self._hb_job is None:    
                        self._hb_job = self.after(HB_PERIOD_MS, self._heartbeat)    

                elif kind == "disc":
                    self.status_var.set(" нет соединения")  
                    self._fw_ver = None
                    self.title("RP2040 Beacon Panel")  
                    self.conn_btn.config(text="Подключить")    
                    self._set_lamp("#808080", "OFFLINE")    
                    self.st_info_var.set("")      
                    self.prog["value"] = 0      
                    self._last_idx = None   # новая посылка после реконнекта — с чистого индекса    
                    self._last_pong = None  # остановить heartbeat          
                    self._st_state = None        
                    self._stmon_on = False   # после реконнекта STMON в прошивке выкл    
                    self._rev_on = False    
                    self.rev_btn.config(text="REV")    
                    self._tx_loop_on = False
                    self.txloop_btn.config(text="TXLOOP")
                    self._beacon_freq = None    
                    self._set_reading = False
                    self._set_request_pending = False
                    self._tx_reading = False
                    self._cancel_pending_gtx()    
                    if self._set_win and self._set_win.winfo_exists():
                        self._set_win.on_beacon_disconnected()

                    if self._flash_job:     # вспышка не должна вернуть цвет поверх OFFLINE    

                        self.after_cancel(self._flash_job)    
                        self._flash_job = None    
                    self._prog_stop()    
                else:  
                    self._log(text, "sys")  
        except queue.Empty:  
            pass  
        if self._set_reading and time.monotonic() > self._read_deadline:
            self._set_reading = False
            self._set_request_pending = False
            self._log(f"!! таймаут чтения SET.TXT (получено строк: {len(self._set_read_lines)})", "sys")
            if self._set_win and self._set_win.winfo_exists():
                self._set_win.load_raw_text("\n".join(self._set_read_lines))
        if self._tx_reading and time.monotonic() > self._read_deadline:
            self._tx_reading = False
            self._log("!! таймаут чтения TX.TXT (нет <<TX_END>>)", "sys")
            if self._sched_win and self._sched_win.winfo_exists():
                self._sched_win.load_raw_text("\n".join(self._tx_read_lines))

    def _confirm_probed_port(self):
        port = self.port_var.get()
        self._cancel_probe()
        self._log(f"автопоиск: маяк подтверждён на {port}", "sys")
        self._set_lamp("#00dd00", "READY")
        self.st_info_var.set("IDLE")

    def _set_lamp(self, color, name):    
        """Базовый цвет лампы + подпись (вспышка вернётся к color)."""    
        self._lamp_color = color    
        self.lamp.itemconfig(self._lamp_id, fill=color)    
        self.lamp_var.set(name)    
    
    def _heartbeat(self):    
        """Раз в секунду: PING + проверка таймаута PONG."""    
        self._hb_job = None    
        if self._last_pong is None:    
            return                          # порт закрыт — цикл остановлен    
        self.tx_q.put("PING")               # эхо >>PING фильтруется в _drain_queue    
        if time.monotonic() - self._last_pong > HB_TIMEOUT_S:      
            self._set_lamp("#808080", "NO LINK")      
            self.status_var.set(" нет ответа — переподключение...")      
            self._st_state = None
            self._refresh_ports()
            port = self.port_var.get().strip()
            if port and self.conn_btn["text"] == "Отключить":
                if self._restart_worker():
                    self.worker.set_port(port)
                    self._last_pong = time.monotonic()
        self._hb_job = self.after(HB_PERIOD_MS, self._heartbeat)    
    
    def _on_pong(self):    
        """PONG: метка времени + короткая вспышка лампы."""    
        self._last_pong = time.monotonic()    
        if self._lamp_color == "#808080":   # был NO LINK/OFFLINE — восстановить      
            self._set_lamp("#00dd00", "READY")      
            self.status_var.set(f" подключено: {getattr(self, '_port', '')}")      
        # вспышка: ярко-красная на передаче, ярко-зелёная в остальных    
        flash = "#a51313" if self._st_state == 7 else "#7fff7f"    
        self.lamp.itemconfig(self._lamp_id, fill=flash)    
        if self._flash_job:    
            self.after_cancel(self._flash_job)    
        self._flash_job = self.after(HB_FLASH_MS,    
            lambda: self.lamp.itemconfig(self._lamp_id, fill=self._lamp_color))    
    
    def _prog_stop(self):    
        if self._prog_job:    
            self.after_cancel(self._prog_job)    
            self._prog_job = None    

    def _update_status(self, m):    
        st = int(m.group(1))    
        name = STATE_NAMES.get(st, f"ST{st}")    
        mode = m.group(2) or "-"    
        # ключ: репорты mode=KEY без freq/sym/ch — лампа + короткий статус    
        if mode == "KEY":    
            if st == 7:    
                self._st_state = 7    
                self._set_lamp("#ff3131", "ON AIR")    
                self.status_var.set(" TX_ACTIVE  mode=KEY (ключ)")    
                self.st_info_var.set("KEY")    
            else:    
                self._st_state = st    
                self.prog["value"] = 0    
                self._set_lamp("#00dd00", "READY")    
                self.status_var.set(f" {name}  mode=KEY")    
                self.st_info_var.set(name)    
            return    
        freq = m.group(3) or "-"  
        wait_str = m.group(4)
        idx, total = m.group(5), m.group(6)  
        ch = m.group(7)  
        if wait_str:
            freq_s = f"{int(freq):,}".replace(",", " ") if freq.isdigit() else freq
            self._set_lamp("#ffee00", "WAIT SLOT")
            self._st_state = 6
            self.prog["value"] = 0
            self.status_var.set(f" WAIT_SLOT  mode={mode}  freq={freq_s}  до старта {wait_str}")
            self.st_info_var.set(f"{mode}  {freq_s} Гц  ожидание {wait_str}")
            return
        sym = ""  
        if ch:  
            cp = int(ch, 16)  
            sym = f" '{chr(cp)}'" if 0x20 <= cp < 0x7F or 0x400 <= cp <= 0x4FF else ""  
        prog = f" sym={idx}/{total}" if idx else ""        
        self.status_var.set(f" {name}  mode={mode}  freq={freq}{prog}{sym}")  
        # лампа + строка состояния + прогресс-бар  
        lamp = {2: ("#00dd00", "READY"), 6: ("#ffee00", "PREPARE"),    
                7: ("#ff3131", "ON AIR"), 8: ("#ffee00", "STOPPING")}    
        color, lname = lamp.get(st, ("gray", name))    
        self._set_lamp(color, lname)    
        self._st_state = st          # для цвета вспышки PONG    
        freq_s = f"{int(freq):,}".replace(",", " ") if freq.isdigit() else freq    
        self.st_info_var.set(f"{mode}  {freq_s} Гц{prog}{sym}"    
                             if mode != "-" else name)    
        if idx and total and int(total) > 0:      
            self.prog.config(maximum=int(total))      
            self.prog["value"] = int(idx)    # бар — только по факту [ST], как в CW  
            self._prog_idx = int(idx)      
            self._prog_total = int(total)      
            self._prog_frac = 0.0      
            self._prog_stop()                # интерполяция отключена для всех мод  
        else:      
            self.prog["value"] = 0      
            self._prog_stop()      
        # Двухступенчатая передача: после окончания RSID (state=7 -> state=2) запускаем основную моду
        if self._pending_gtx:
            if mode == "RSID" and st in (6, 7, 8):
                self._rsid_seen_tx = True
            elif st == 2 and self._rsid_seen_tx:
                cmd_to_send = self._pending_gtx
                self._cancel_pending_gtx()
                # Пауза 1000 мс (1 сек) перед стартом основной моды
                self._pending_job = self.after(1000, lambda c=cmd_to_send: self._send(c))
        elif self._tx_loop_on and self._last_loop_cmd:
            if st in (6, 7):
                self._loop_seen_tx = True
            elif st == 2 and self._loop_seen_tx:
                self._loop_seen_tx = False
                cmd_to_send = self._last_loop_cmd
                self._pending_job = self.after(300, lambda c=cmd_to_send: self._send(c))

        # окно «Передаётся»: сброс на TX_PREPARE, накопление по смене idx    
        if st == 6:                              # TX_PREPARE — новая посылка    
            self._tx_chars = []    
            self._last_idx = None    
            self.tx_text_var.set("")    
        elif st == 7 and ch and idx is not None and idx != self._last_idx:  
            cp = int(ch, 16)  
            if cp == 0:  
                return                       # ch=U+0000 — символ ещё не назначен,  
                                             # idx НЕ запоминаем: реальный символ  
                                             # придёт с тем же idx  
            c = chr(cp) if 0x20 <= cp < 0x7F or 0x400 <= cp <= 0x4FF else "·"  
            self._tx_chars.append(c)  
            self.tx_text_var.set("".join(self._tx_chars))  
            self._last_idx = idx  

    def _log_select_all(self, _=None):  
        self.log.tag_add("sel", "1.0", "end")  
        return "break"  
  
    def _log_copy_all(self):  
        self.log.tag_add("sel", "1.0", "end")  
        self.log.event_generate("<<Copy>>")  
  
    def _log_clear(self):    
        self.log.delete("1.0", "end")    
        self._tx_chars = []    
        self._last_idx = None    
        self.tx_text_var.set("")    

    def _entry_menu(self, w, allow_clear=False):  
        """ПКМ-меню Вырезать/Копировать/Вставить (+ Очистить) + Ctrl+V/C/X в любой раскладке."""  
        menu = tk.Menu(w, tearoff=0)  
        menu.add_command(label="Вырезать",   command=lambda: w.event_generate("<<Cut>>"))  
        menu.add_command(label="Копировать", command=lambda: w.event_generate("<<Copy>>"))  
        menu.add_command(label="Вставить",   command=lambda: w.event_generate("<<Paste>>"))  
        if allow_clear:
            menu.add_separator()
            menu.add_command(label="Очистить", command=lambda: w.delete(0, "end"))
        w.bind("<Button-3>", lambda e: menu.tk_popup(e.x_root, e.y_root))  

        # Биндинги по keycode (физическая клавиша) — работают в любой раскладке.  
        # Windows keycodes: V=86, C=67, X=88, A=65  
        def _on_ctrl_key(e):  
            if not (e.state & 0x4):          # Ctrl не зажат — пропускаем  
                return  
            ev = {86: "<<Paste>>", 67: "<<Copy>>", 88: "<<Cut>>"}.get(e.keycode)  
            if ev:  
                e.widget.event_generate(ev)  
                return "break"  
        w.bind("<KeyPress>", _on_ctrl_key, add="+")  

    def _log(self, text, tag=None):    
        self.log.insert("end", text + "\n", tag)    
        # держим не более ~5000 строк — обрезаем старые    
        if int(self.log.index("end-1c").split(".")[0]) > 5000:    
            self.log.delete("1.0", "1000.0")    
        self.log.see("end")
        # В файл LOGGING.TXT не пишем посимвольные тики прогресс-бара (sym=...)
        if tag == "st" and " sym=" in text:
            return
        try:
            if os.path.exists(LOG_TXT_FILE) and os.path.getsize(LOG_TXT_FILE) >= 2 * 1024 * 1024:
                os.replace(LOG_TXT_FILE, os.path.join(APP_DIR, "LOGGING.OLD.TXT"))
            ts = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
            with open(LOG_TXT_FILE, "a", encoding="utf-8") as lf:
                lf.write(f"[{ts}] {text}\n")
        except Exception:
            pass
  
    def _on_close(self):  
        if self.worker is not None:
            self.worker.stop()
            self.worker.join(timeout=1.5)
        self.destroy()  

    def _open_sched_editor(self):
        if self._sched_win and self._sched_win.winfo_exists():
            self._sched_win.lift()
            self._sched_win.focus_force()
            if self.conn_btn["text"] == "Отключить":
                self._send("GTXREAD")
            return
        self._sched_win = ScheduleEditor(self)
        if self.conn_btn["text"] == "Отключить":
            self.after(100, lambda: self._send("GTXREAD"))

    def _request_set_read(self):
        if self.conn_btn["text"] != "Отключить":
            return
        if self._set_request_pending or self._set_reading:
            return
        self._set_request_pending = True
        self._send("GSETREAD")

    def _open_set_editor(self):
        if self._set_win and self._set_win.winfo_exists():
            self._set_win.lift()
            self._set_win.focus_force()
            self._request_set_read()
            return
        self._set_win = PinSettingsEditor(self)
        if self.conn_btn["text"] == "Отключить":
            self.after(100, self._request_set_read)

    def _open_pic_editor(self):
        if getattr(self, "_pic_win", None) and self._pic_win.winfo_exists():
            self._pic_win.lift()
            self._pic_win.focus_force()
            return
        self._pic_win = SstvPictureEditor(self)

class ScheduleEditor(tk.Toplevel):
    """Интерактивный редактор расписания TX.TXT (цепочки NEXT + свой текст |)."""

    SCHED_MODES = [
        "CW", "RTTY", "HELL", "JTTY", "FT8", "WSPR", "AX25", "PSK31", "QRSS",
        "MFSK", "FSQ", "IFKP", "NAVTEX", "CONTESTIA", "DOMINOEX", "OLIVIA",
        "THOR", "SSTV", "WHELL", "OFF",
    ]
    MACROS = [
        "{CALL}", "{LOC}", "{GPS}", "{GLOC}", "{FREQ}", "{MODE}", "{WPM}",
        "{TIME}", "{DATE}", "{TEMP}", "{RSID}", "{CAR=3}", "{PAUSE=2}", "{REP=2}",
    ]
    WHELL_PRESETS = {
        "7×14: 50 Гц, 50 мс (стандарт)": 5050,
        "7×14: 25 Гц, 30 мс (быстрый)": 2530,
        "7×14: 20 Гц, 25 мс (узкий)": 2025,
        "7×14: 35 Гц, 40 мс (средний)": 3540,
        "16×24: 30 Гц, 30 мс (жирный)": 103030,
        "16×24: 20 Гц, 25 мс (жирн. узкий)": 102025,
        "16×24: 50 Гц, 40 мс (крупный)": 105040,
    }

    def __init__(self, master: BeaconPanel):
        super().__init__(master)
        self.panel = master
        self.title("Редактор расписания маяка (TX.TXT)")
        self.geometry("940x630")
        self.minsize(840, 540)

        self.tasks = []
        self._build_ui()

    def _build_ui(self):
        # Верхняя панель кнопок обмена
        top = ttk.Frame(self)
        top.pack(fill="x", padx=8, pady=6)
        ttk.Button(top, text="📥 Прочитать с маяка", command=self._read_from_beacon).pack(side="left", padx=(0, 4))
        ttk.Button(top, text="💾 Записать на маяк", command=self._write_to_beacon).pack(side="left", padx=4)
        ttk.Separator(top, orient="vertical").pack(side="left", fill="y", padx=8)
        ttk.Button(top, text="📂 Открыть файл...", command=self._open_file).pack(side="left", padx=4)
        ttk.Button(top, text="💾 Сохранить в файл...", command=self._save_file).pack(side="left", padx=4)

        # Общие параметры маяка ([CALL], [QTH], [MSG])
        hdr = ttk.LabelFrame(self, text="Общие параметры по умолчанию (TX.TXT)")
        hdr.pack(fill="x", padx=8, pady=4)

        ttk.Label(hdr, text="Позывной [CALL]:").grid(row=0, column=0, sticky="w", padx=4, pady=3)
        self.call_var = tk.StringVar(value="RU0AOG")
        ttk.Entry(hdr, textvariable=self.call_var, width=14).grid(row=0, column=1, sticky="w", padx=4, pady=3)

        ttk.Label(hdr, text="QTH [QTH]:").grid(row=0, column=2, sticky="w", padx=(12, 4), pady=3)
        self.qth_var = tk.StringVar(value="NO66AA")
        ttk.Entry(hdr, textvariable=self.qth_var, width=10).grid(row=0, column=3, sticky="w", padx=4, pady=3)

        ttk.Label(hdr, text="Общий текст [MSG]:").grid(row=1, column=0, sticky="w", padx=4, pady=3)
        self.msg_var = tk.StringVar(value="VVV DE {CALL}/B {LOC} {TEMP}")
        self.msg_ent = ttk.Entry(hdr, textvariable=self.msg_var)
        self.msg_ent.grid(row=1, column=1, columnspan=5, sticky="we", padx=4, pady=3)
        hdr.columnconfigure(5, weight=1)

        # Кнопки быстрой вставки макросов в [MSG]
        mfr = ttk.Frame(hdr)
        mfr.grid(row=2, column=1, columnspan=5, sticky="w", padx=4, pady=(0, 4))
        for m in self.MACROS:
            ttk.Button(mfr, text=m, width=len(m) + 1,
                       command=lambda tok=m: self._insert_macro(self.msg_ent, tok)).pack(side="left", padx=1)

        # Таблица задач [TASK_00..31]
        tfr = ttk.LabelFrame(self, text="Задачи расписания и цепочки (до 32 слотов)")
        tfr.pack(fill="both", expand=True, padx=8, pady=4)

        cols = ("idx", "en", "trig", "mode", "freq", "param", "win", "ivl", "msg")
        self.tree = ttk.Treeview(tfr, columns=cols, show="headings", height=9, selectmode="browse")
        headers = [
            ("idx", "№", 34), ("en", "Вкл", 40), ("trig", "Запуск / Дни", 105),
            ("mode", "Мода", 85), ("freq", "Частота, Гц", 95),
            ("param", "Парам / Бод", 125), ("win", "Окно", 85),
            ("ivl", "Интерв/Пауза", 85), ("msg", "Текст задачи (пусто = [MSG])", 220),
        ]
        for cid, title, w in headers:
            self.tree.heading(cid, text=title)
            self.tree.column(cid, width=w, anchor="center" if cid in ("idx", "en", "win", "ivl") else "w")
        self.tree.pack(side="left", fill="both", expand=True, padx=(4, 0), pady=4)
        self.tree.bind("<<TreeviewSelect>>", self._on_select_row)

        sb = ttk.Scrollbar(tfr, orient="vertical", command=self.tree.yview)
        sb.pack(side="right", fill="y", pady=4, padx=(0, 4))
        self.tree.configure(yscrollcommand=sb.set)

        # Кнопки управления списком задач
        bfr = ttk.Frame(self)
        bfr.pack(fill="x", padx=8, pady=2)
        ttk.Button(bfr, text="+ Добавить задачу", command=lambda: self._add_task(False)).pack(side="left", padx=2)
        ttk.Button(bfr, text="+ Добавить шаг цепочки (NEXT)", command=lambda: self._add_task(True)).pack(side="left", padx=2)
        ttk.Button(bfr, text="Дублировать", command=self._dup_task).pack(side="left", padx=2)
        ttk.Button(bfr, text="▲ Вверх", command=lambda: self._move_task(-1)).pack(side="left", padx=2)
        ttk.Button(bfr, text="▼ Вниз", command=lambda: self._move_task(1)).pack(side="left", padx=2)
        ttk.Button(bfr, text="Удалить", command=self._del_task).pack(side="right", padx=2)

        # Форма редактирования выбранной задачи
        efr = ttk.LabelFrame(self, text="Параметры выбранной задачи")
        efr.pack(fill="x", padx=8, pady=6)

        self.t_en_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(efr, text="Активна", variable=self.t_en_var).grid(row=0, column=0, padx=4, pady=3, sticky="w")

        self.t_next_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(efr, text="Следом за пред. (NEXT)", variable=self.t_next_var,
                        command=self._on_toggle_next).grid(row=0, column=1, columnspan=2, padx=4, pady=3, sticky="w")

        ttk.Label(efr, text="Мода:").grid(row=0, column=3, padx=4, pady=3, sticky="e")
        self.t_mode_var = tk.StringVar(value="CW")
        self.t_mode_cb = ttk.Combobox(efr, textvariable=self.t_mode_var, values=self.SCHED_MODES, width=11, state="readonly")
        self.t_mode_cb.grid(row=0, column=4, padx=4, pady=3, sticky="w")
        self.t_mode_cb.bind("<<ComboboxSelected>>", self._on_edit_mode)

        ttk.Label(efr, text="Частота (Гц):").grid(row=0, column=5, padx=4, pady=3, sticky="e")
        self.t_freq_var = tk.StringVar(value="14065000")
        ttk.Entry(efr, textvariable=self.t_freq_var, width=12).grid(row=0, column=6, padx=4, pady=3, sticky="w")

        ttk.Label(efr, text="Парам/Подрежим:").grid(row=0, column=7, padx=4, pady=3, sticky="e")
        self.t_param_var = tk.StringVar(value="20")
        self.t_param_cb = ttk.Combobox(efr, textvariable=self.t_param_var, width=13)
        self.t_param_cb.grid(row=0, column=8, padx=4, pady=3, sticky="w")

        ttk.Label(efr, text="Дни (DAILY / 1..7):").grid(row=1, column=0, columnspan=2, padx=4, pady=3, sticky="e")
        self.t_days_var = tk.StringVar(value="DAILY")
        self.t_days_ent = ttk.Entry(efr, textvariable=self.t_days_var, width=11)
        self.t_days_ent.grid(row=1, column=2, padx=4, pady=3, sticky="w")

        ttk.Label(efr, text="Окно:").grid(row=1, column=3, padx=4, pady=3, sticky="e")
        wfr = ttk.Frame(efr)
        wfr.grid(row=1, column=4, padx=4, pady=3, sticky="w")
        self.t_start_var = tk.StringVar(value="00:00")
        self.t_end_var = tk.StringVar(value="23:59")
        self.t_start_ent = ttk.Entry(wfr, textvariable=self.t_start_var, width=6)
        self.t_start_ent.pack(side="left")
        ttk.Label(wfr, text="-").pack(side="left", padx=2)
        self.t_end_ent = ttk.Entry(wfr, textvariable=self.t_end_var, width=6)
        self.t_end_ent.pack(side="left")

        self.t_ivl_lbl = ttk.Label(efr, text="Интервал (мин / Sсек):")
        self.t_ivl_lbl.grid(row=1, column=5, padx=4, pady=3, sticky="e")
        self.t_ivl_var = tk.StringVar(value="S60")
        ttk.Entry(efr, textvariable=self.t_ivl_var, width=8).grid(row=1, column=6, padx=4, pady=3, sticky="w")

        # Доп. поля RTTY (бод и разнос)
        ttk.Label(efr, text="RTTY бод / разнос:").grid(row=1, column=7, padx=4, pady=3, sticky="e")
        rfr = ttk.Frame(efr)
        rfr.grid(row=1, column=8, padx=4, pady=3, sticky="w")
        self.t_baud_var = tk.StringVar(value="45.45")
        self.t_shift_var = tk.StringVar(value="170")
        ttk.Combobox(rfr, textvariable=self.t_baud_var, width=6,
                     values=("45.45", "50", "75", "100", "110", "150", "300")).pack(side="left")
        ttk.Label(rfr, text="/").pack(side="left", padx=2)
        ttk.Combobox(rfr, textvariable=self.t_shift_var, width=5,
                     values=("170", "-170", "850", "-850")).pack(side="left")

        # Индивидуальный текст задачи (после |)
        ttk.Label(efr, text="Текст задачи (|):").grid(row=2, column=0, columnspan=2, padx=4, pady=3, sticky="e")
        self.t_msg_var = tk.StringVar(value="")
        self.t_msg_ent = ttk.Entry(efr, textvariable=self.t_msg_var)
        self.t_msg_ent.grid(row=2, column=2, columnspan=6, padx=4, pady=3, sticky="we")

        ttk.Button(efr, text="✔ Применить", command=self._apply_row).grid(row=2, column=8, padx=4, pady=4, sticky="e")

        # Быстрая вставка макросов в текст выбранной задачи
        tmfr = ttk.Frame(efr)
        tmfr.grid(row=3, column=2, columnspan=7, sticky="w", padx=4, pady=(0, 4))
        for m in self.MACROS:
            ttk.Button(tmfr, text=m, width=len(m) + 1,
                       command=lambda tok=m: self._insert_macro(self.t_msg_ent, tok)).pack(side="left", padx=1)

        efr.columnconfigure(6, weight=1)

    def _insert_macro(self, entry_w, tok):
        pos = entry_w.index(tk.INSERT)
        entry_w.insert(pos, tok)

    def _on_toggle_next(self):
        is_nxt = self.t_next_var.get()
        st = "disabled" if is_nxt else "normal"
        self.t_days_ent.config(state=st)
        self.t_start_ent.config(state=st)
        self.t_end_ent.config(state=st)
        if is_nxt:
            self.t_ivl_lbl.config(text="Пауза после пред. (Sсек):")
            if not self.t_ivl_var.get().upper().startswith("S"):
                self.t_ivl_var.set("S5")
        else:
            self.t_ivl_lbl.config(text="Интервал (мин / Sсек):")

    def _on_edit_mode(self, _=None):
        m = self.t_mode_var.get()
        self.t_param_cb.config(state="normal")
        if m in SUBMODE_MAP:
            opts = [f"{k} ({v[0]})" for k, v in SUBMODE_MAP[m].items()]
            self.t_param_cb.config(values=opts)
            dflt = SUBMODE_DEFAULTS[m]
            self.t_param_var.set(f"{dflt} ({SUBMODE_MAP[m][dflt][0]})")
        elif m == "CW":
            self.t_param_cb.config(values=CW_WPM_PRESETS)
            if not self.t_param_var.get().isdigit():
                self.t_param_var.set("20")
        elif m == "WHELL":
            opts = [f"{k} ({v})" for k, v in self.WHELL_PRESETS.items()]
            self.t_param_cb.config(values=opts)
            self.t_param_var.set(opts[0])
        elif m == "RSID":
            self.t_param_cb.config(values=[f"{k} ({v})" for k, v in RSID_NAMES.items()])
        elif m == "RTTY":
            self.t_param_cb.config(values=("0",), state="disabled")
            self.t_param_var.set("0")
        else:
            self.t_param_cb.config(values=())
            self.t_param_var.set("0")

    def _extract_param_num(self, raw):
        raw = raw.strip()
        m = re.search(r"\((\d+)\)", raw)
        if m:
            return m.group(1)
        return raw if raw.isdigit() else "0"

    def _format_param_display(self, t):
        m = t["mode"]
        p = t["param"]
        if m == "RTTY":
            b = t["baud"] or "45.45"
            sh = t["shift"] or "170"
            return f"{b} bd, {sh} Hz"
        if m in SUBMODE_MAP:
            for k, v in SUBMODE_MAP[m].items():
                if str(v[0]) == str(p):
                    return f"{k} ({p})"
        if m == "WHELL":
            try:
                val = int(p or "0")
            except ValueError:
                val = 0
            if val <= 0:
                return "7×14 50Hz 50ms"
            fid = val // 100000
            st  = (val // 100) % 1000 or 50
            ms  = val % 100 or 50
            return f"{'16×24' if fid else '7×14'} {st}Hz {ms}ms"
        if m == "CW":
            return f"{p or '20'} WPM"
        return p if p and p != "0" else "-"

    def _refresh_tree(self, sel_idx=None):
        self.tree.delete(*self.tree.get_children())
        for i, t in enumerate(self.tasks):
            trig_disp = f"↳ NEXT ({t['interval']})" if t.get("is_next") else t["days"]
            win_disp = "-" if t.get("is_next") else f"{t['start']}-{t['end']}"
            self.tree.insert("", "end", iid=str(i), values=(
                f"{i:02d}",
                "ДА" if t["active"] else "нет",
                trig_disp,
                t["mode"],
                t["freq"],
                self._format_param_display(t),
                win_disp,
                t["interval"],
                t.get("msg") or "[общий MSG]",
            ))
        if sel_idx is not None and 0 <= sel_idx < len(self.tasks):
            self.tree.selection_set(str(sel_idx))
            self._on_select_row()

    def _on_select_row(self, _=None):
        sel = self.tree.selection()
        if not sel:
            return
        idx = int(sel[0])
        t = self.tasks[idx]
        self.t_en_var.set(t["active"])
        self.t_next_var.set(bool(t.get("is_next", False)))
        self.t_mode_var.set(t["mode"])
        self._on_edit_mode()
        self.t_freq_var.set(t["freq"])
        if t["mode"] in SUBMODE_MAP:
            found = False
            for k, v in SUBMODE_MAP[t["mode"]].items():
                if str(v[0]) == str(t["param"]):
                    self.t_param_var.set(f"{k} ({v[0]})")
                    found = True
                    break
            if not found:
                self.t_param_var.set(t["param"])
        elif t["mode"] == "WHELL":
            found = False
            p_str = "5050" if str(t["param"]) in ("", "0") else str(t["param"])
            for k, v in self.WHELL_PRESETS.items():
                if str(v) == p_str:
                    self.t_param_var.set(f"{k} ({v})")
                    found = True
                    break
            if not found:
                self.t_param_var.set(p_str)
        else:
            self.t_param_var.set(t["param"])
        self.t_days_var.set(t["days"])
        self.t_start_var.set(t["start"])
        self.t_end_var.set(t["end"])
        self.t_ivl_var.set(t["interval"])
        self.t_baud_var.set(t["baud"] or "45.45")
        self.t_shift_var.set(t["shift"] or "170")
        self.t_msg_var.set(t.get("msg", ""))
        self._on_toggle_next()

    def _apply_row(self):
        sel = self.tree.selection()
        if not sel:
            return
        idx = int(sel[0])
        freq = self.t_freq_var.get().strip()
        if not freq.isdigit() or not (8000 <= int(freq) <= 256000000):
            self.panel._log("!! Редактор: частота должна быть от 8000 до 256000000 Гц", "sys")
            return
        is_nxt = self.t_next_var.get()
        if is_nxt and idx == 0:
            self.panel._log("!! Редактор: первая задача (№00) не может иметь триггер NEXT", "sys")
            is_nxt = False
            self.t_next_var.set(False)
            self._on_toggle_next()
        self.tasks[idx] = {
            "active": self.t_en_var.get(),
            "is_next": is_nxt,
            "mode": self.t_mode_var.get(),
            "days": "NEXT" if is_nxt else (self.t_days_var.get().strip() or "DAILY"),
            "start": self.t_start_var.get().strip() or "00:00",
            "end": self.t_end_var.get().strip() or "23:59",
            "interval": self.t_ivl_var.get().strip() or ("S5" if is_nxt else "S60"),
            "freq": freq,
            "param": self._extract_param_num(self.t_param_var.get()),
            "baud": self.t_baud_var.get().strip() or "45.45",
            "shift": self.t_shift_var.get().strip() or "170",
            "msg": self.t_msg_var.get().strip(),
        }
        self._refresh_tree(idx)

    def _add_task(self, is_next=False):
        if len(self.tasks) >= 32:
            return
        if is_next and len(self.tasks) == 0:
            is_next = False
        self.tasks.append({
            "active": True, "is_next": is_next,
            "mode": "THOR" if is_next else "CW",
            "days": "NEXT" if is_next else "DAILY",
            "start": "00:00", "end": "23:59",
            "interval": "S5" if is_next else "S60",
            "freq": self.panel.freq_var.get().strip() or "14065000",
            "param": "11" if is_next else "20",
            "baud": "45.45", "shift": "170",
            "msg": "",
        })
        self._refresh_tree(len(self.tasks) - 1)

    def _dup_task(self):
        sel = self.tree.selection()
        if not sel or len(self.tasks) >= 32:
            return
        idx = int(sel[0])
        self.tasks.insert(idx + 1, dict(self.tasks[idx]))
        self._refresh_tree(idx + 1)

    def _move_task(self, delta):
        sel = self.tree.selection()
        if not sel:
            return
        idx = int(sel[0])
        nxt = idx + delta
        if 0 <= nxt < len(self.tasks):
            self.tasks[idx], self.tasks[nxt] = self.tasks[nxt], self.tasks[idx]
            if self.tasks[0].get("is_next"):
                self.tasks[0]["is_next"] = False
                self.tasks[0]["days"] = "DAILY"
            self._refresh_tree(nxt)

    def _del_task(self):
        sel = self.tree.selection()
        if not sel:
            return
        idx = int(sel[0])
        del self.tasks[idx]
        if self.tasks and self.tasks[0].get("is_next"):
            self.tasks[0]["is_next"] = False
            self.tasks[0]["days"] = "DAILY"
        self._refresh_tree(min(idx, len(self.tasks) - 1))

    def load_raw_text(self, raw):
        self.tasks = []
        for line in raw.splitlines():
            s = line.strip()
            if not s or s.startswith(";") or s.startswith("#"):
                continue
            if s.startswith("[CALL]="):
                self.call_var.set(s[7:].strip())
            elif s.startswith("[QTH]="):
                self.qth_var.set(s[6:].strip())
            elif s.startswith("[MSG]="):
                self.msg_var.set(s[6:].strip())
            elif re.match(r"^\[TASK_\d{2}\]=", s, re.I):
                val = s.split("=", 1)[1].strip()
                if "|" in val:
                    head, custom_msg = val.split("|", 1)
                    custom_msg = custom_msg.strip()
                else:
                    head, custom_msg = val, ""
                parts = [p.strip() for p in head.split(",")]
                if len(parts) < 6:
                    continue
                m_raw = parts[0].upper()
                active = (m_raw != "OFF")
                alias_map = {
                    "MFSK16": ("MFSK", None),
                    "FT4": ("FT8", "4"),
                    "JS8": ("FT8", "10"),
                    "DFCW": ("QRSS", "103"),
                    "FSKCW": ("QRSS", "203"),
                }
                if not active:
                    mode, forced_p = "CW", None
                elif m_raw in alias_map:
                    mode, forced_p = alias_map[m_raw]
                else:
                    mode, forced_p = m_raw, None
                is_nxt = parts[1].upper() in ("NEXT", "CHAIN")
                p_val = parts[6] if len(parts) > 6 and parts[6] else (forced_p or "0")
                b_val = parts[7] if len(parts) > 7 and parts[7] else "45.45"
                sh_val = parts[8] if len(parts) > 8 and parts[8] else "170"
                # Если в старом файле записано 8 полей (...,4545,170 без нулевого param)
                if mode == "RTTY" and len(parts) == 8 and p_val in ("45", "4545", "50", "5000", "75", "7500", "100", "10000", "110", "150", "300"):
                    sh_val = b_val
                    b_val = "45.45" if p_val in ("45", "4545") else (str(int(p_val) // 100) if int(p_val) >= 1000 else p_val)
                    p_val = "0"
                self.tasks.append({
                    "active": active,
                    "is_next": is_nxt,
                    "mode": mode if mode in self.SCHED_MODES else "CW",
                    "days": "NEXT" if is_nxt else (parts[1] or "DAILY"),
                    "start": parts[2] or "00:00",
                    "end": parts[3] or "23:59",
                    "interval": parts[4] or ("S5" if is_nxt else "S60"),
                    "freq": parts[5] or "14065000",
                    "param": p_val,
                    "baud": b_val,
                    "shift": sh_val,
                    "msg": custom_msg,
                })
        self._refresh_tree(0 if self.tasks else None)
        self.panel._log(f"TX.TXT загружен: {len(self.tasks)} задач", "sys")

    def build_raw_text(self):
        lines = [
            "; Расписание передач RP2040_CW_Beacon (цепочки NEXT и индивидуальные тексты)",
            f"[CALL]={self.call_var.get().strip() or 'N0CALL'}",
            f"[QTH]={self.qth_var.get().strip() or 'XX00XX'}",
            f"[MSG]={self.msg_var.get().strip() or 'DE {CALL}/B {LOC}'}",
        ]
        for i, t in enumerate(self.tasks[:32]):
            mode_out = t["mode"] if t["active"] else "OFF"
            days_out = "NEXT" if (t.get("is_next") and i > 0) else (t["days"] or "DAILY")
            row = [
                mode_out, days_out, t["start"], t["end"], t["interval"], t["freq"],
            ]
            if t["mode"] == "RTTY":
                row.extend([t["param"] or "0", t["baud"] or "45.45", t["shift"] or "170"])
            elif t["mode"] == "WSPR" or (t["param"] and t["param"] != "0"):
                row.append(t["param"] or "20")
            line = f"[TASK_{i:02d}]=" + ",".join(row)
            if t.get("msg"):
                line += " | " + t["msg"]
            lines.append(line)
        return "\r\n".join(lines) + "\r\n"

    def _read_from_beacon(self):
        self.panel._send("GTXREAD")

    def _write_to_beacon(self):
        raw = self.build_raw_text()
        self.panel.tx_q.put("GTXWRITE")
        self.panel.tx_q.put("<<TX_BEGIN>>")
        for line in raw.splitlines():
            self.panel.tx_q.put(line)
        self.panel.tx_q.put("<<TX_END>>")
        self.panel._log(">> GTXWRITE (обновление TX.TXT во Flash)", "tx")
        self.panel.after(1200, lambda: self.panel._send("SCHED"))
        self.panel.after(1800, lambda: self.panel._send("GTXREAD"))

    def _open_file(self):
        from tkinter import filedialog
        path = filedialog.askopenfilename(
            title="Открыть TX.TXT",
            filetypes=[("TXT", "*.txt"), ("Все файлы", "*.*")],
        )
        if path:
            with open(path, "r", encoding="utf-8", errors="replace") as f:
                self.load_raw_text(f.read())

    def _save_file(self):
        from tkinter import filedialog
        path = filedialog.asksaveasfilename(
            title="Сохранить TX.TXT",
            defaultextension=".txt",
            initialfile="TX.TXT",
            filetypes=[("TXT", "*.txt"), ("Все файлы", "*.*")],
        )
        if path:
            with open(path, "w", encoding="utf-8", newline="") as f:
                f.write(self.build_raw_text())


class PinSettingsEditor(tk.Toplevel):
    """Двухколоночное окно настройки GPIO-пинов, питания, УМ и ФНЧ поддиапазонов (SET.TXT)."""

    PIN_CHOICES = ["-1"] + [str(i) for i in range(30)]
    PWR_MODES   = ["0: Выкл", "1: Авто", "2: Всегда вкл"]
    INV_CHOICES = ["0: Прямой (HIGH)", "1: Инверсный (LOW)"]
    SUB_MODES   = ["0: Прямой (1 из 4)", "1: Двоичный (1..4)"]

    # Левая колонка групп
    LEFT_GROUPS = [
        ("ВЧ-выход, индикация и управление", [
            ("VFO",            "Активный генератор (AUTO / DDS / SI5351)", "AUTO", ["AUTO", "DDS", "SI5351"]),
            ("PIN_FREQ_OUT",   "ВЧ-выход DDS (21/23/24/25=GPOUT, прочие=PIO)", "2", PIN_CHOICES),
            ("SI5351_CLK_OUT", "Выход Si5351 (0=CLK0, 1=CLK1, 2=CLK2)", "0: CLK0", ["0: CLK0", "1: CLK1", "2: CLK2"]),
            ("PIN_RGB",        "Адресный RGB WS2812 (23=YD, 16=Zero, -1=выкл)", "23", PIN_CHOICES),
            ("PIN_LED",      "Внешний светодиод индикации TX (-1 = выкл)", "25", PIN_CHOICES),
            ("LED_INV",      "Полярность индикатора TX [PIN_LED]", "0: Прямой (HIGH)", INV_CHOICES),
            ("PIN_MODE_SW",  "Тумблер режима на GND (LOW=CW-TX, HIGH=Маяк)", "-1", PIN_CHOICES),
            ("PIN_ENC_A",    "Валкодер: фаза A", "-1", PIN_CHOICES),
            ("PIN_ENC_B",    "Валкодер: фаза B", "-1", PIN_CHOICES),
            ("PIN_ENC_BTN",  "Валкодер: кнопка (на GND)", "-1", PIN_CHOICES),
            ("ENC_DIV",      "Делитель валкодера (4=мех, 32..128=оптич.)", "4", ["1", "2", "4", "8", "16", "32", "64", "128", "256"]),
            ("PIN_1WIRE",    "Датчик температуры 1-Wire (DS18B20)", "-1", PIN_CHOICES),
        ]),
        ("Питание периферии и усилителя мощности", [
            ("PIN_AMP_ACT",  "Управление УМ / ВЧ-ключом (активен при TX)", "3", PIN_CHOICES),
            ("PIN_PWR_SI",   "Ключ питания синтезатора Si5351", "-1", PIN_CHOICES),
            ("PWR_SI_MODE",  "Режим питания Si5351", "1: Авто", PWR_MODES),
            ("PIN_PWR_DS",   "Ключ питания часов DS3231", "-1", PIN_CHOICES),
            ("PWR_DS_MODE",  "Режим питания часов DS3231", "1: Авто", PWR_MODES),
            ("PIN_PWR_BM",   "Питание термодатчика DS18B20 / климата", "-1", PIN_CHOICES),
            ("PWR_BM_MODE",  "Режим питания термодатчика DS18B20", "1: Авто", PWR_MODES),
            ("PIN_PWR_GPS",  "Ключ питания GPS-приёмника (NEO)", "-1", PIN_CHOICES),
            ("PWR_GPS_MODE", "Режим питания GPS-приёмника", "1: Авто", PWR_MODES),
            ("PWR_INV",      "Полярность ключей питания и УМ", "0: Прямой (HIGH)", INV_CHOICES),
        ]),
    ]

    # Правая колонка групп
    RIGHT_GROUPS = [
        ("Внешний телеграфный ключ", [
            ("PIN_KEY_DIT",   "Педаль «точка» / прямой ключ (на GND)", "-1", PIN_CHOICES),
            ("PIN_KEY_DAH",   "Педаль «тире» (на GND)", "-1", PIN_CHOICES),
            ("PIN_KEY_SPEED", "Потенциометр скорости WPM (ADC 26..28)", "-1", ["-1", "26", "27", "28"]),
            ("PIN_KEY_TONE",  "Пищалка самоконтроля (PWM)", "-1", PIN_CHOICES),
            ("KEY_MODE",      "Режим ключа (0=off,1=IamA,2=IamB,3=Str,4=Bug,5=Ult,6=Pln)", "1", ["0", "1", "2", "3", "4", "5", "6"]),
            ("KEY_WPM",       "Скорость по умолчанию (5..60 WPM)", "20", None),
            ("KEY_WPM_MIN",   "Мин. скорость потенциометра (WPM)", "10", None),
            ("KEY_WPM_MAX",   "Макс. скорость потенциометра (WPM)", "40", None),
            ("KEY_TONE_HZ",   "Тон самоконтроля (200..2000 Гц)", "700", None),
            ("KEY_FREQ",      "Частота ключа, Гц (0 = последняя CW-частота)", "0", None),
        ]),
        ("Коммутация поддиапазонов ФНЧ / ДПФ (в IDLE обесточены)", [
            ("PIN_SUBBAND_1", "Пин поддиапазона 1 (f <= F1)", "-1", PIN_CHOICES),
            ("PIN_SUBBAND_2", "Пин поддиапазона 2 (F1 < f <= F2)", "-1", PIN_CHOICES),
            ("PIN_SUBBAND_3", "Пин поддиапазона 3 (F2 < f <= F3)", "-1", PIN_CHOICES),
            ("PIN_SUBBAND_4", "Пин поддиапазона 4 (f > F3)", "-1", PIN_CHOICES),
            ("SUBBAND_BIN",   "Логика кодирования поддиапазонов", "0: Прямой (1 из 4)", SUB_MODES),
            ("SUBBAND_INV",   "Активный уровень пинов поддиапазонов", "0: Прямой (HIGH)", INV_CHOICES),
            ("SUBBAND_F1",    "Граница диапазонов 1 -> 2, Гц", "4000000", None),
            ("SUBBAND_F2",    "Граница диапазонов 2 -> 3, Гц", "11000000", None),
            ("SUBBAND_F3",    "Граница диапазонов 3 -> 4, Гц", "22000000", None),
        ]),
        ("GPS-приёмник и Bluetooth (JDY-33 SPP)", [
            ("PIN_GPS_RX",   "UART RX от GPS (1,5,9,13,17,21,25,29)", "-1", ["-1", "1", "5", "9", "13", "17", "21", "25", "29"]),
            ("PIN_GPS_PPS",  "Импульс 1PPS от GPS (-1 = не используется)", "-1", PIN_CHOICES),
            ("PIN_BT_RX",    "Bluetooth JDY-33: UART RX (-1 = выкл)", "-1", ["-1", "1", "5", "9", "13", "17", "21", "25", "29"]),
            ("PIN_BT_TX",    "Bluetooth JDY-33: UART TX (-1 = выкл)", "-1", ["-1", "0", "4", "8", "12", "16", "20", "24", "28"]),
        ]),
        ("Синтезатор Si5351 и калибровка генераторов", [
            ("SI5351_XTAL",  "Кварц Si5351, Гц (25000000 или 27000000)", "25000000", ["25000000", "27000000"]),
            ("SI5351_PPB",   "Коррекция частоты Si5351 (ppb, +/-)", "0", None),
            ("XOSC_PPB",     "Коррекция кварца RP2040 XOSC (ppb, +/-)", "0", None),
            ("APRS_FREQ",    "Частота АПРС / KISS TNC, Гц (144800000=УКВ)", "144800000", None),
            ("APRS_BAUD",    "Скорость АПРС / KISS TNC (1200=УКВ, 300=КВ)", "1200", ["1200", "300", "600", "2400"]),
        ]),
    ]

    def __init__(self, master: BeaconPanel):
        super().__init__(master)
        self.panel = master
        self.title("Настройки пинов, питания и поддиапазонов (SET.TXT)")
        scr_w = self.winfo_screenwidth()
        scr_h = self.winfo_screenheight()
        win_w = min(1320, max(1120, scr_w - 60))    # стартовая ширина окна
        win_h = min(760, max(620, scr_h - 80))      # стартовая высота окна
        # self.geometry(f"{win_w}x{win_h}")
        self.geometry("1120x770")                   # задать размер окна жёстко
        self.minsize(1120, 770)                     # минимальные размеры окна


        self.vars = {}          # tag -> tk.StringVar
        self.widgets = {}       # tag -> tk.Widget
        self.sys_used = {}      # int(gpio) -> "DS3231(SDA), OLED(SDA)"
        self.extra_lines = []   # прочие строки SET.TXT
        self._poll_timeout_job = None

        self._build_ui()
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        if self.panel.conn_btn["text"] == "Отключить":
            self._arm_read_timeout()

    def _build_ui(self):
        cols_fr = ttk.Frame(self)
        cols_fr.pack(fill="both", expand=True, padx=8, pady=6)
        cols_fr.columnconfigure(0, weight=1)
        cols_fr.columnconfigure(1, weight=1)

        left_col = ttk.Frame(cols_fr)
        left_col.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        right_col = ttk.Frame(cols_fr)
        right_col.grid(row=0, column=1, sticky="nsew", padx=(6, 0))

        top = ttk.Frame(left_col)
        top.pack(fill="x", pady=(0, 4))
        ttk.Button(top, text="📥 Прочитать с маяка", command=self._read_from_beacon).pack(side="left", padx=(0, 4))
        ttk.Button(top, text="💾 Записать на маяк", command=self._write_to_beacon).pack(side="left", padx=4)
        ttk.Separator(top, orient="vertical").pack(side="left", fill="y", padx=6)
        ttk.Button(top, text="📂 Открыть SET.TXT...", command=self._open_file).pack(side="left", padx=4)
        ttk.Button(top, text="💾 Сохранить в файл...", command=self._save_file).pack(side="left", padx=4)

        self.warn_var = tk.StringVar(value="Конфликтов пинов не обнаружено")
        self.warn_lbl = ttk.Label(left_col, textvariable=self.warn_var, foreground="darkgreen", font=("Segoe UI", 9, "bold"))
        self.warn_lbl.pack(fill="x", padx=2, pady=(0, 4))

        # Секция системных пинов, занятых обнаруженными на плате устройствами (только чтение)
        self.sys_lf = ttk.LabelFrame(left_col, text="Занятые пины (устройства на плате — только просмотр)")
        self.sys_lf.pack(fill="x", pady=(0, 4))
        init_msg = "Опрос занятых пинов с маяка..." if self.panel.conn_btn["text"] == "Отключить" else "Маяк не подключён"
        self.sys_info_var = tk.StringVar(value=init_msg)
        ttk.Label(self.sys_lf, textvariable=self.sys_info_var, foreground="#444444", font=("Consolas", 9)).pack(
            fill="x", padx=8, pady=4
        )

        self._build_groups(left_col, self.LEFT_GROUPS)
        self._build_groups(right_col, self.RIGHT_GROUPS)

    def _build_groups(self, parent, groups):
        for grp_title, items in groups:
            lf = ttk.LabelFrame(parent, text=grp_title)
            lf.pack(fill="x", pady=3)
            for r, (tag, desc, dflt, choices) in enumerate(items):
                ttk.Label(lf, text=f"[{tag}]", font=("Consolas", 9, "bold"), width=15).grid(row=r, column=0, sticky="w", padx=4, pady=1)
                var = tk.StringVar(value=dflt)
                var.trace_add("write", lambda *_: self._check_conflicts())
                self.vars[tag] = var
                if choices is not None:
                    w_width = 16 if len(choices[0]) > 4 else 7
                    w = ttk.Combobox(lf, textvariable=var, values=choices, width=w_width, state="readonly")
                else:
                    w = ttk.Entry(lf, textvariable=var, width=10)
                w.grid(row=r, column=1, sticky="w", padx=4, pady=1)
                self.widgets[tag] = w
                ttk.Label(lf, text=desc, wraplength=280, justify="left").grid(
                    row=r, column=2, sticky="w", padx=6, pady=1
                )

    def _raw_val(self, tag, dflt=""):
        v = self.vars[tag].get().strip() if tag in self.vars else dflt
        return v.split(":", 1)[0].strip() if ":" in v else (v or dflt)

    def _set_choice_val(self, tag, num_str):
        if tag not in self.vars:
            return
        for grp_list in (self.LEFT_GROUPS, self.RIGHT_GROUPS):
            for _, items in grp_list:
                for t, _, _, choices in items:
                    if t == tag and choices:
                        for ch in choices:
                            if ch.split(":", 1)[0].strip() == num_str:
                                self.vars[tag].set(ch)
                                return
                        w = self.widgets.get(tag)
                        if w is not None:
                            w.config(values=list(choices) + [num_str])
        self.vars[tag].set(num_str)

    def _check_conflicts(self):
        used = {p: f"Устройство ({names})" for p, names in self.sys_used.items()}
        conflicts = []
        user_cnt = 0
        for tag, var in self.vars.items():
            if not tag.startswith("PIN_"):
                continue
            val = self._raw_val(tag)
            if val.isdigit() and int(val) >= 0:
                p = int(val)
                user_cnt += 1
                if p in used:
                    conflicts.append(f"GPIO {p}: {used[p]} и [{tag}]")
                else:
                    used[p] = f"[{tag}]"
        if conflicts:
            self.warn_var.set("⚠ КОНФЛИКТ ПИНОВ: " + "; ".join(conflicts))
            self.warn_lbl.config(foreground="red")
        else:
            self.warn_var.set(f"✔ Конфликтов GPIO не обнаружено (системных: {len(self.sys_used)}, назначено: {user_cnt})")
            self.warn_lbl.config(foreground="darkgreen")

    def load_raw_text(self, raw):
        self.extra_lines = []
        self.sys_used = {}
        known = set(self.vars.keys())
        for line in raw.splitlines():
            s = line.strip()
            if not s:
                continue
            if s.startswith(";SYS_USED="):
                payload = s[len(";SYS_USED="):].strip()
                by_pin = {}
                for item in payload.split(","):
                    if ":" not in item:
                        continue
                    p_str, dev_str = item.split(":", 1)
                    if p_str.strip().isdigit():
                        p = int(p_str.strip())
                        by_pin.setdefault(p, [])
                        if dev_str.strip() not in by_pin[p]:
                            by_pin[p].append(dev_str.strip())
                self.sys_used = {p: ", ".join(devs) for p, devs in sorted(by_pin.items())}
                continue
            if s.startswith(";") or s.startswith("#"):
                continue
            m = re.match(r"^\[([A-Za-z0-9_]+)\]\s*=\s*(.*)$", s)
            if m:
                tag, val = m.group(1).upper(), m.group(2).strip()
                if tag in ("LED_ENABLE", "RGB_ENABLE"):
                    if val == "0":
                        self._set_choice_val("PIN_RGB", "-1")
                    continue
                if tag in known:
                    self._set_choice_val(tag, val)
                else:
                    self.extra_lines.append(f"[{tag}]={val}")

        self._cancel_read_timeout()
        if self.sys_used:
            rows = [f"GPIO {p:<2d} -> {devs} (занято устройством)" for p, devs in self.sys_used.items()]
            self.sys_info_var.set("\n".join(rows))
        else:
            self.sys_info_var.set("Обнаруженных I2C/OLED устройств на плате нет")

        self._check_conflicts()
        self.panel._log("SET.TXT загружен в окно настроек пинов", "sys")

    def _arm_read_timeout(self):
        self._cancel_read_timeout()
        self._poll_timeout_job = self.after(2500, self._on_read_timeout)

    def _cancel_read_timeout(self):
        if self._poll_timeout_job:
            try:
                self.after_cancel(self._poll_timeout_job)
            except Exception:
                pass
            self._poll_timeout_job = None

    def _on_read_timeout(self):
        self._poll_timeout_job = None
        self.panel._set_request_pending = False
        if self.winfo_exists():
            self.sys_info_var.set("Обнаруженных I2C/OLED устройств нет (нет ответа GSETREAD)")

    def on_beacon_disconnected(self):
        self._cancel_read_timeout()
        self.panel._set_request_pending = False
        if self.winfo_exists():
            self.sys_info_var.set("Связь с маяком прервана (ожидание переподключения...)")

    def _on_close(self):
        self._cancel_read_timeout()
        self.panel._set_request_pending = False
        self.panel._set_win = None
        self.destroy()

    def build_raw_text(self):
        dflts = {}
        for grp in (self.LEFT_GROUPS, self.RIGHT_GROUPS):
            for _, items in grp:
                for tag, _, dflt, _ in items:
                    dflts[tag] = dflt.split(":", 1)[0].strip() if ":" in dflt else dflt
        extra_map = {}
        other_extras = []
        for ln in self.extra_lines:
            m = re.match(r"^\[([A-Za-z0-9_]+)\]\s*=\s*(.*)$", ln.strip())
            if m:
                extra_map[m.group(1).upper()] = m.group(2).strip()
            else:
                other_extras.append(ln)

        def get_v(tag, fallback=""):
            if tag in self.vars:
                return self._raw_val(tag, dflts.get(tag, fallback))
            return extra_map.pop(tag, fallback)

        blocks = [
            ("1. ВЧ-тракт, синтезатор и калибровка",
             "; VFO: AUTO | DDS | SI5351; PIN_FREQ_OUT: 21/23/24/25=GPOUT, иные=PIO, -1=выкл", [
                ("VFO", get_v("VFO", "AUTO")),
                ("PIN_FREQ_OUT", get_v("PIN_FREQ_OUT", "5")),
                ("SI5351_CLK_OUT", get_v("SI5351_CLK_OUT", "0")),
                ("SI5351_XTAL", get_v("SI5351_XTAL", "25000000")),
                ("SI5351_PPB", get_v("SI5351_PPB", "0")),
                ("XOSC_PPB", get_v("XOSC_PPB", "0")),
                ("REVERSE", get_v("REVERSE", "0")),
                ("FREQ_PANEL", get_v("FREQ_PANEL", "14065000")),
                ("PDDS_CLEAN_SNAP", get_v("PDDS_CLEAN_SNAP", "1")),
                ("PDDS_SNAP_RANGE", get_v("PDDS_SNAP_RANGE", "500")),
            ]),
            ("2. Усилитель мощности и ключи питания",
             "; PWR_*_MODE: 0=выкл, 1=авто по требованию, 2=всегда вкл; PWR_INV: 0=HIGH, 1=LOW", [
                ("PIN_AMP_ACT", get_v("PIN_AMP_ACT", "-1")),
                ("PWR_INV", get_v("PWR_INV", "0")),
                ("PIN_PWR_SI", get_v("PIN_PWR_SI", "-1")),
                ("PWR_SI_MODE", get_v("PWR_SI_MODE", "1")),
                ("PIN_PWR_DS", get_v("PIN_PWR_DS", "-1")),
                ("PWR_DS_MODE", get_v("PWR_DS_MODE", "1")),
                ("PIN_PWR_BM", get_v("PIN_PWR_BM", "-1")),
                ("PWR_BM_MODE", get_v("PWR_BM_MODE", "1")),
                ("PIN_PWR_GPS", get_v("PIN_PWR_GPS", "-1")),
                ("PWR_GPS_MODE", get_v("PWR_GPS_MODE", "1")),
            ]),
            ("3. Коммутация поддиапазонов ФНЧ / ДПФ",
             "; SUBBAND_BIN: 0=1 из 4, 1=двоичный 1..4; SUBBAND_INV: 0=HIGH, 1=LOW", [
                ("PIN_SUBBAND_1", get_v("PIN_SUBBAND_1", "-1")),
                ("PIN_SUBBAND_2", get_v("PIN_SUBBAND_2", "-1")),
                ("PIN_SUBBAND_3", get_v("PIN_SUBBAND_3", "-1")),
                ("PIN_SUBBAND_4", get_v("PIN_SUBBAND_4", "-1")),
                ("SUBBAND_BIN", get_v("SUBBAND_BIN", "0")),
                ("SUBBAND_INV", get_v("SUBBAND_INV", "0")),
                ("SUBBAND_F1", get_v("SUBBAND_F1", "4000000")),
                ("SUBBAND_F2", get_v("SUBBAND_F2", "11000000")),
                ("SUBBAND_F3", get_v("SUBBAND_F3", "22000000")),
            ]),
            ("4. Датчики, GPS и Bluetooth (JDY-33)", None, [
                ("PIN_1WIRE", get_v("PIN_1WIRE", "-1")),
                ("PIN_GPS_RX", get_v("PIN_GPS_RX", "-1")),
                ("PIN_GPS_PPS", get_v("PIN_GPS_PPS", "-1")),
                ("PIN_BT_RX", get_v("PIN_BT_RX", "-1")),
                ("PIN_BT_TX", get_v("PIN_BT_TX", "-1")),
            ]),
            ("5. Индикация, тумблер и валкодер",
             "; PIN_RGB: 16=RP2040-Zero, 23=YD-RP2040, -1=выкл; ENC_DIV: 4=мех, 32..128=оптический", [
                ("PIN_RGB", get_v("PIN_RGB", "23")),
                ("PIN_LED", get_v("PIN_LED", "25")),
                ("LED_INV", get_v("LED_INV", "0")),
                ("PIN_MODE_SW", get_v("PIN_MODE_SW", "-1")),
                ("PIN_ENC_A", get_v("PIN_ENC_A", "-1")),
                ("PIN_ENC_B", get_v("PIN_ENC_B", "-1")),
                ("PIN_ENC_BTN", get_v("PIN_ENC_BTN", "-1")),
                ("ENC_DIV", get_v("ENC_DIV", "4")),
            ]),
            ("6. Внешний телеграфный ключ",
             "; KEY_MODE: 0=off, 1=iambicA, 2=iambicB, 3=straight, 4=bug, 5=ultimatic, 6=plain", [
                ("PIN_KEY_DIT", get_v("PIN_KEY_DIT", "-1")),
                ("PIN_KEY_DAH", get_v("PIN_KEY_DAH", "-1")),
                ("PIN_KEY_SPEED", get_v("PIN_KEY_SPEED", "-1")),
                ("PIN_KEY_TONE", get_v("PIN_KEY_TONE", "-1")),
                ("KEY_MODE", get_v("KEY_MODE", "1")),
                ("KEY_WPM", get_v("KEY_WPM", "20")),
                ("KEY_WPM_MIN", get_v("KEY_WPM_MIN", "10")),
                ("KEY_WPM_MAX", get_v("KEY_WPM_MAX", "40")),
                ("KEY_WEIGHT", get_v("KEY_WEIGHT", "100")),
                ("KEY_TONE_HZ", get_v("KEY_TONE_HZ", "700")),
                ("KEY_WD_S", get_v("KEY_WD_S", "60")),
                ("KEY_FREQ", get_v("KEY_FREQ", "0")),
            ]),
            ("7. Система и AX.25 / APRS",
             "; APRS_FREQ: частота АПРС / KISS TNC, Гц (144800000=УКВ, 10147600=КВ); APRS_BAUD: 1200 или 300", [
                ("SCAN_EXCLUDE", get_v("SCAN_EXCLUDE", "16,25")),
                ("LOG_FORMAT", get_v("LOG_FORMAT", "0")),
                ("DEBUG", get_v("DEBUG", "1")),
                ("APRS_FREQ", get_v("APRS_FREQ", "144800000")),
                ("APRS_BAUD", get_v("APRS_BAUD", "1200")),
                ("AX25_DEST_CALL", get_v("AX25_DEST_CALL", "APRS")),
                ("AX25_DEST_SSID", get_v("AX25_DEST_SSID", "0")),
                ("AX25_INVERT", get_v("AX25_INVERT", "0")),
            ]),
        ]

        lines = ["; RP2040_CW_Beacon — конфигурация оборудования (SET.TXT)"]
        for title, hint, pairs in blocks:
            lines.append("")
            lines.append(f";=== {title} ===")
            if hint:
                lines.append(hint)
            for k, v in pairs:
                lines.append(f"[{k}]={v}")
        if extra_map or other_extras:
            lines.append("")
            lines.append(";=== Прочие параметры ===")
            for k, v in extra_map.items():
                lines.append(f"[{k}]={v}")
            lines.extend(other_extras)
        return "\n".join(lines) + "\n"

    def _read_from_beacon(self):
        if self.panel.conn_btn["text"] != "Отключить":
            self.sys_info_var.set("Маяк не подключён")
            return
        self.sys_info_var.set("Опрос занятых пинов с маяка...")
        self._arm_read_timeout()
        self.panel._request_set_read()

    def _write_to_beacon(self):
        raw = self.build_raw_text()
        self.sys_info_var.set("Запись SET.TXT во Flash...")
        self._arm_read_timeout()
        self.panel.tx_q.put("GSETWRITE")
        self.panel.tx_q.put("<<SET_BEGIN>>")
        for line in raw.splitlines():
            self.panel.tx_q.put(line)
        self.panel.tx_q.put("<<SET_END>>")
        self.panel._log(">> GSETWRITE (обновление SET.TXT во Flash)", "tx")
        self.panel.after(1800, lambda: self._read_from_beacon() if self.winfo_exists() else None)

    def _open_file(self):
        from tkinter import filedialog
        path = filedialog.askopenfilename(title="Открыть SET.TXT", filetypes=[("TXT", "*.txt"), ("Все файлы", "*.*")])
        if path:
            with open(path, "r", encoding="utf-8", errors="replace") as f:
                self.load_raw_text(f.read())

    def _save_file(self):
        from tkinter import filedialog
        path = filedialog.asksaveasfilename(title="Сохранить SET.TXT", defaultextension=".txt", initialfile="SET.TXT", filetypes=[("TXT", "*.txt"), ("Все файлы", "*.*")])
        if path:
            with open(path, "w", encoding="utf-8", newline="") as f:
                f.write(self.build_raw_text())


class SstvPictureEditor(tk.Toplevel):
    """Конвертер и загрузчик пользовательской картинки PIC_00.BMP (320x256 или 640x496 HD 24-bit) и просмотр штатных PIC_01..03.BMP."""

    PREV_W = 320
    PREV_H = 256

    def __init__(self, master: BeaconPanel):
        super().__init__(master)
        self.panel = master
        self.title("Картинки SSTV (PIC_00.BMP — своя, PIC_01..03.BMP — штатные)")
        self.geometry("520x505")
        self.resizable(False, False)
        self._slot = 0
        self._img_w = 320
        self._img_h = 256
        self._rgb_bytes = self._make_default_bars(320, 256)
        self._photo = None
        self._slot_btns = {}
        self._build_ui()
        self._load_from_beacon_drive(silent=True)
        self._render_preview()

    def _slot_filename(self):
        return f"PIC_{self._slot:02d}.BMP"

    def _target_size(self):
        return (640, 496) if self._res_var.get().startswith("640") else (320, 256)

    def _build_ui(self):
        top = ttk.Frame(self)
        top.pack(fill="x", padx=8, pady=(6, 2))
        ttk.Button(top, text="📂 Выбрать фото...", command=self._pick_image).pack(side="left", padx=(0, 4))
        ttk.Button(top, text="🎨 Полосы", command=self._reset_bars).pack(side="left", padx=4)
        self._res_var = tk.StringVar(value="320×256 (Стандарт)")
        res_cb = ttk.Combobox(
            top, textvariable=self._res_var, width=19, state="readonly",
            values=("320×256 (Стандарт)", "640×496 (HD)"),
        )
        res_cb.pack(side="right", padx=2)
        res_cb.bind("<<ComboboxSelected>>", lambda _: self._on_res_change())

        sfr = ttk.LabelFrame(self, text="Слоты на диске маяка (#0 = пользовательский, #1..#3 = штатные)")
        sfr.pack(fill="x", padx=8, pady=4)
        slot_defs = (
            (0, "#0 PIC_00 (Своя)"),
            (1, "#1 PIC_01"),
            (2, "#2 PIC_02"),
            (3, "#3 PIC_03"),
        )
        for sid, label in slot_defs:
            b = ttk.Button(sfr, text=label, command=lambda s=sid: self._select_slot(s))
            b.pack(side="left", padx=3, pady=3)
            self._slot_btns[sid] = b

        self.drive_var = tk.StringVar(value="USB-диск маяка: поиск...")
        ttk.Label(self, textvariable=self.drive_var, foreground="#333333").pack(fill="x", padx=10, pady=(2, 2))

        self.canvas = tk.Canvas(self, width=self.PREV_W, height=self.PREV_H, bg="black", relief="sunken", bd=1)
        self.canvas.pack(pady=4)

        bot = ttk.Frame(self)
        bot.pack(fill="x", padx=8, pady=6)
        self._write_btn = ttk.Button(bot, text="💾 Записать PIC_00.BMP на маяк", command=self._save_to_beacon_drive)
        self._write_btn.pack(side="left", padx=4)
        ttk.Button(bot, text="📥 Прочитать с маяка", command=lambda: self._load_from_beacon_drive(False)).pack(side="left", padx=4)
        ttk.Button(bot, text="Сохранить BMP...", command=self._save_local_bmp).pack(side="right", padx=4)

    def _select_slot(self, slot_id: int):
        self._slot = slot_id
        if self.panel.mode_var.get() != "SSTV":
            self.panel.mode_var.set("SSTV")
            self.panel._on_mode()
        slot_names = {0: "Слот #0 (Своя)", 1: "Слот #1 (Вышка)", 2: "Слот #2 (Спутник)", 3: "Слот #3 (Яги)"}
        self.panel.sstv_slot_var.set(slot_names.get(slot_id, "Слот #0 (Своя)"))
        self._write_btn.config(state="normal" if slot_id == 0 else "disabled")
        self._load_from_beacon_drive(silent=True)
        self._render_preview()

    def _find_beacon_drive(self):
        for letter in string.ascii_uppercase:
            root = f"{letter}:\\"
            if os.path.exists(os.path.join(root, "SET.TXT")) and os.path.exists(os.path.join(root, "TX.TXT")):
                return root
        return None

    def _make_default_bars(self, w=320, h=256):
        bars = [
            (235, 235, 235), (235, 235, 0), (0, 235, 235), (0, 235, 0),
            (235, 0, 235),   (235, 0, 0),   (0, 0, 235),   (16, 16, 16),
        ]
        row = bytearray()
        for x in range(w):
            r, g, b = bars[(x * 8) // w]
            row.extend((r, g, b))
        return bytes(row) * h

    def _on_res_change(self):
        tw, th = self._target_size()
        if Image is not None and self._rgb_bytes:
            im = Image.frombytes("RGB", (self._img_w, self._img_h), self._rgb_bytes)
            im = im.resize((tw, th), Image.Resampling.LANCZOS)
            self._img_w, self._img_h = tw, th
            self._rgb_bytes = im.tobytes()
        else:
            self._img_w, self._img_h = tw, th
            self._rgb_bytes = self._make_default_bars(tw, th)
        self._render_preview()

    def _reset_bars(self):
        tw, th = self._target_size()
        self._img_w, self._img_h = tw, th
        self._rgb_bytes = self._make_default_bars(tw, th)
        self._render_preview()

    def _render_preview(self):
        if self._img_w == self.PREV_W and self._img_h == self.PREV_H:
            prev_bytes = self._rgb_bytes
        else:
            prev = bytearray(self.PREV_W * self.PREV_H * 3)
            for py in range(self.PREV_H):
                sy = (py * self._img_h) // self.PREV_H
                srow = sy * self._img_w * 3
                drow = py * self.PREV_W * 3
                for px in range(self.PREV_W):
                    sx = (px * self._img_w) // self.PREV_W
                    prev[drow + px * 3 : drow + px * 3 + 3] = self._rgb_bytes[srow + sx * 3 : srow + sx * 3 + 3]
            prev_bytes = bytes(prev)
        ppm = f"P6\n{self.PREV_W} {self.PREV_H}\n255\n".encode("ascii") + prev_bytes
        self._photo = tk.PhotoImage(data=ppm)
        self.canvas.delete("all")
        self.canvas.create_image(0, 0, anchor="nw", image=self._photo)

    def _pick_image(self):
        path = filedialog.askopenfilename(
            title="Выберите изображение для SSTV",
            filetypes=[("Изображения", "*.bmp;*.png;*.jpg;*.jpeg;*.gif"), ("Все файлы", "*.*")],
        )
        if not path:
            return
        tw, th = self._target_size()
        try:
            if Image is not None:
                im = Image.open(path).convert("RGB")
                im.thumbnail((tw, th), Image.Resampling.LANCZOS)
                bg = Image.new("RGB", (tw, th), (0, 0, 0))
                bg.paste(im, ((tw - im.width) // 2, (th - im.height) // 2))
                self._img_w, self._img_h = tw, th
                self._rgb_bytes = bg.tobytes()
            elif path.lower().endswith(".bmp"):
                with open(path, "rb") as f:
                    raw = f.read()
                self._load_bmp_bytes(raw)
            else:
                messagebox.showwarning(
                    "Pillow не установлен",
                    "Для загрузки JPG/PNG установите библиотеку: pip install pillow\n"
                    "Либо выберите готовый 24-bit BMP (до 640×496).",
                    parent=self,
                )
                return
            self._render_preview()
        except Exception as e:
            messagebox.showerror("Ошибка загрузки", str(e), parent=self)

    def _build_bmp_bytes(self):
        w, h = self._img_w, self._img_h
        bmp_stride = ((w * 3) + 3) & ~3
        img_bytes = bmp_stride * h
        file_size = 54 + img_bytes
        hdr = struct.pack(
            "<2sIHHI IIIHHIIIIII",
            b"BM", file_size, 0, 0, 54,
            40, w, h, 1, 24,
            0, img_bytes, 2835, 2835, 0, 0,
        )
        out = bytearray(hdr)
        src_stride = w * 3
        pad = b"\x00" * (bmp_stride - src_stride)
        for y in range(h - 1, -1, -1):
            row = self._rgb_bytes[y * src_stride : (y + 1) * src_stride]
            for x in range(0, src_stride, 3):
                out.extend((row[x + 2], row[x + 1], row[x]))
            if pad:
                out.extend(pad)
        return bytes(out)

    def _load_bmp_bytes(self, raw):
        if len(raw) < 54 or raw[:2] != b"BM":
            raise ValueError("Файл не является BMP")
        off = struct.unpack_from("<I", raw, 10)[0]
        w, h = struct.unpack_from("<ii", raw, 18)
        bpp = struct.unpack_from("<H", raw, 28)[0]
        ah = abs(h)
        if not (16 <= w <= 640 and 16 <= ah <= 496) or bpp != 24:
            raise ValueError(f"Поддерживается 24-bit BMP от 16×16 до 640×496 (получено {w}×{ah} {bpp}-bit)")
        bmp_stride = ((w * 3) + 3) & ~3
        rgb = bytearray(w * ah * 3)
        dst_stride = w * 3
        for y in range(ah):
            bmp_y = (ah - 1 - y) if h > 0 else y
            src = off + bmp_y * bmp_stride
            dst = y * dst_stride
            for x in range(0, dst_stride, 3):
                rgb[dst + x]     = raw[src + x + 2]
                rgb[dst + x + 1] = raw[src + x + 1]
                rgb[dst + x + 2] = raw[src + x]
        self._img_w, self._img_h = w, ah
        self._res_var.set("640×496 (HD)" if w >= 640 else "320×256 (Стандарт)")
        self._rgb_bytes = bytes(rgb)

    def _load_from_beacon_drive(self, silent=False):
        drv = self._find_beacon_drive()
        if not drv:
            self.drive_var.set("USB-диск маяка: не найден (подключите кабель USB)")
            if not silent:
                messagebox.showwarning("Диск не найден", "USB-диск маяка (с SET.TXT и TX.TXT) не обнаружен.", parent=self)
            return
        fname = self._slot_filename()
        kind_txt = "пользовательский слот" if self._slot == 0 else "штатная заставка (только чтение)"
        self.drive_var.set(f"USB-диск {drv} — #{self._slot} {fname} ({kind_txt})")
        pic_path = os.path.join(drv, fname)
        if os.path.exists(pic_path):
            try:
                with open(pic_path, "rb") as f:
                    self._load_bmp_bytes(f.read())
                self._render_preview()
                if not silent:
                    self.panel._log(f"{fname} ({self._img_w}×{self._img_h}) прочитан с диска {drv}", "sys")
            except Exception as e:
                if not silent:
                    messagebox.showerror(f"Ошибка чтения {fname}", str(e), parent=self)

    def _save_to_beacon_drive(self):
        if self._slot != 0:
            messagebox.showinfo("Штатный слот", "Слоты #1..#3 являются штатными. Выберите слот #0 (PIC_00.BMP) для записи.", parent=self)
            return
        drv = self._find_beacon_drive()
        fname = "PIC_00.BMP"
        if not drv:
            messagebox.showwarning("Диск не найден", "USB-диск маяка не найден в системе.", parent=self)
            return

        try:
            pic_path = os.path.join(drv, fname)
            data = self._build_bmp_bytes()
            total = len(data)
            pad_len = (-total) & 4095
            padded = data + (b"\x00" * pad_len)
            with open(pic_path, "wb", buffering=0) as f:
                for off in range(0, len(padded), 4096):
                    f.write(padded[off : off + 4096])
                    os.fsync(f.fileno())
                    time.sleep(0.025)
                    pct = min(100, int((off + 4096) * 100 / len(padded)))
                    self.drive_var.set(f"Запись {fname} во Flash маяка: {pct}%...")
                    self.update_idletasks()
            time.sleep(0.8)
            self.drive_var.set(f"USB-диск маяка: {drv} — {fname} записан ({total} Б)")
            self.panel._log(f"{fname} ({total} Б) записан во Flash на {drv}", "sys")
        except Exception as e:
            messagebox.showerror(f"Ошибка записи {fname}", str(e), parent=self)


    def _save_local_bmp(self):
        fname = self._slot_filename()
        path = filedialog.asksaveasfilename(
            title=f"Сохранить {fname}", defaultextension=".bmp", initialfile=fname,
            filetypes=[("BMP 24-bit", "*.bmp")],
        )
        if path:
            with open(path, "wb") as f:
                f.write(self._build_bmp_bytes())


if __name__ == "__main__":  
    BeaconPanel().mainloop()

