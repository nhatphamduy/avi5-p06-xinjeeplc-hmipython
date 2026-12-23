"""Giao diện Tkinter điều khiển PLC Xinje XD5E-60 (Máy AVI5 - Foxconn P05)."""

from __future__ import annotations

import queue
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import messagebox, ttk
from typing import Callable

from event_log import MachineLogger
from controller import Avi5Controller, MachineStatus
from plc_sim import LadderSimClient
from plc_map import (
    DEFAULT_BAUDRATE,
    DEFAULT_MODBUS_PORT,
    DEFAULT_PARITY,
    DEFAULT_PLC_IP,
    DEFAULT_STOPBITS,
    DEFAULT_UNIT_ID,
    INPUT_MAP,
    JOG_HEARTBEAT_S,
    OUTPUT_MAP,
    STEP_GROUPS,
)
from xinje_modbus import (
    XinjeModbusRTUClient,
    XinjeModbusTCPClient,
)


# Kết quả D110 mà vision giả trả lần lượt trong chế độ SIM
SIM_VISION = {
    "luân phiên 1,2,3,1": (1, 2, 3, 1),
    "luôn 1": (1,),
    "luôn 2": (2,),
    "3 rồi 1": (3, 1),
    "3 rồi 2": (3, 2),
    "3 rồi 3 (lỗi)": (3, 3),
    "mã lạ 5 (lỗi)": (5,),
}


# Màu
BG, CARD, INK, MUTED, LINE = "#eef2f6", "#ffffff", "#0f172a", "#64748b", "#d8dee8"
RED, GREEN, ORANGE, BLUE, GRAY, OFF = "#dc2626", "#16a34a", "#ea580c", "#2563eb", "#475569", "#d5dbe4"

# (khóa, tên hiển thị)
TEACH_ROWS = [("t1", "Nhận hàng"), ("t2", "Trả line 1"), ("t3", "Trả line 2"), ("c1", "Chụp 1"), ("c2", "Chụp 2")]
# (tên, cảm biến: giới hạn -, home, giới hạn +)
AXES = {"transfer": ("Băng chuyển", ("X2", "X0", "X1")), "camera": ("Camera", ("X7", "X5", "X6"))}
IN_NAMES = {
    "X0": "BC home", "X1": "BC giới hạn +", "X2": "BC giới hạn −", "X3": "BC vị trí 1", "X4": "BC vị trí 2",
    "X5": "Cam home", "X6": "Cam giới hạn +", "X7": "Cam giới hạn −", "X10": "Chặn vào", "X11": "Chặn ra",
    "X12": "Kẹp ngắn vào", "X13": "Kẹp ngắn ra", "X14": "Kẹp dài vào", "X15": "Kẹp dài ra",
    "X16": "Line 2 đầu vào", "X17": "Line 2 đầu ra", "X20": "Nút dừng khẩn", "X21": "Nút start", "X22": "Nút reset",
    "X24": "Đầu vào", "X25": "Đầu ra", "X26": "Giữa băng", "X27": "An toàn", "X30": "Máy sau L1",
}
OUT_NAMES = {
    "Y0": "BC xung", "Y1": "Cam xung", "Y4": "BC chiều", "Y5": "Cam chiều", "Y6": "Đèn camera",
    "Y10": "Chặn vào", "Y11": "Chặn ra", "Y12": "Kẹp ngắn vào", "Y13": "Kẹp ngắn ra", "Y14": "Kẹp dài vào",
    "Y15": "Kẹp dài ra", "Y16": "Line 2 chạy", "Y17": "Line 2 đảo", "Y20": "Gọi máy trước",
    "Y24": "Băng tải chạy", "Y25": "Băng tải đảo",
}

RESET_TEXT = "↻  RESET (giữ 5s)"


class Avi5GUI:
    def __init__(self, root: tk.Tk, auto_sim: bool = False) -> None:
        self.root = root
        self.root.title("AVI5")
        self.root.geometry("820x720")
        self.root.minsize(760, 720)

        self.controller: Avi5Controller | None = None
        self.logger = MachineLogger()
        self._poll_stop = threading.Event()
        self._poll_thread: threading.Thread | None = None
        self._cmd_queue: queue.Queue[tuple[Callable[[], None], str] | None] = queue.Queue()
        self._cmd_thread: threading.Thread | None = None
        self._ui_queue: queue.Queue[tuple[str, object]] = queue.Queue()
        self._active_jog: str | None = None
        self._last_status: MachineStatus | None = None
        self._leds: dict[str, list[tk.Label]] = {}
        self._manual: list[tuple[tk.Widget, str | None]] = []  # widget bị khóa khi Auto
        self._locked = False
        self._lock_notes: list[tk.Label] = []
        self._shown: dict[str, int] = {}  # giá trị PLC đang hiện trong ô nhập

        self.var_mode = tk.StringVar(value="SIM" if auto_sim else "TCP")
        self.var_sim_vision = tk.StringVar(value=next(iter(SIM_VISION)))
        self.var_ip = tk.StringVar(value=DEFAULT_PLC_IP)
        self.var_port = tk.StringVar(value=str(DEFAULT_MODBUS_PORT))
        self.var_unit = tk.StringVar(value=str(DEFAULT_UNIT_ID))
        self.var_com = tk.StringVar(value="COM3")
        self.var_baud = tk.StringVar(value=str(DEFAULT_BAUDRATE))
        self.var_swap_words = tk.BooleanVar(value=False)

        self.var_transfer_pos = tk.StringVar(value="0")
        self.var_camera_pos = tk.StringVar(value="0")
        self.var_state = tk.StringVar(value="CHƯA KẾT NỐI")
        self.var_vision = tk.StringVar(value="—")
        self.var_steps = tk.StringVar(value="")
        self.var_msg = tk.StringVar(value="")
        self._teach_entries = {key: tk.StringVar(value="0") for key, _ in TEACH_ROWS}
        self.var_auto_speed_in = tk.StringVar(value="0")
        self.var_auto_acc_in = tk.StringVar(value="0")
        self.var_cam_speed_in = tk.StringVar(value="0")
        self.var_cam_acc_in = tk.StringVar(value="0")
        self.var_times = [tk.StringVar(value="0") for _ in range(3)]  # giây

        self._build_style()
        self._build_ui()
        self._on_mode_change()

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.bind("<FocusOut>", self._on_focus_out)
        self.root.after(80, self._drain_ui_queue)

        # Tự kết nối khi mở (TCP tới PLC, hoặc mô phỏng). Lỗi thì không bật hộp thoại.
        self.root.after(200, lambda: self._connect(quiet=True))

    # ------------------------------------------------------------------
    # Dựng giao diện
    # ------------------------------------------------------------------
    def _build_style(self) -> None:
        style = ttk.Style(self.root)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("TNotebook", background=BG, borderwidth=0)
        style.configure("TNotebook.Tab", font=("Segoe UI", 11, "bold"), padding=(22, 7))
        style.map("TNotebook.Tab", background=[("selected", CARD)], foreground=[("selected", INK)])
        style.configure("TCombobox", padding=3)
        self.root.configure(bg=BG)

    def _card(self, parent: tk.Widget, title: str = "") -> tk.Frame:
        outer = tk.Frame(parent, bg=CARD, highlightbackground=LINE, highlightthickness=1)
        if title:
            tk.Label(outer, text=title.upper(), bg=CARD, fg=MUTED, font=("Segoe UI", 9, "bold")).pack(
                anchor="w", padx=12, pady=(8, 0)
            )
        body = tk.Frame(outer, bg=CARD)
        body.pack(fill="both", expand=True, padx=12, pady=(4, 10))
        outer.body = body  # type: ignore[attr-defined]
        return outer

    def _button(self, parent: tk.Widget, text: str, color: str, command=None, size: int = 10, **kw) -> tk.Button:
        opts = dict(text=text, bg=color, fg="white", activebackground=color, activeforeground="white",
                    font=("Segoe UI", size, "bold"), relief="flat", cursor="hand2", padx=12, disabledforeground="#cbd5e1")
        opts.update(kw)
        if command:
            opts["command"] = command
        return tk.Button(parent, **opts)

    def _lockable(self, widget):
        color = widget.cget("bg") if isinstance(widget, tk.Button) else None
        self._manual.append((widget, color))
        return widget

    def _lockable_button(self, *args, **kw) -> tk.Button:
        return self._lockable(self._button(*args, **kw))

    def _set_locked(self, locked: bool) -> None:
        if locked == self._locked:
            return
        self._locked = locked
        if locked and self._active_jog:
            self._stop_reset() if self._active_jog == "reset" else self._stop_jog(self._active_jog)
        for widget, color in self._manual:
            widget.configure(state="disabled" if locked else "normal")
            if color:
                widget.configure(bg=OFF if locked else color, cursor="arrow" if locked else "hand2")
        for lbl in self._lock_notes:
            if locked:
                lbl.pack(fill="x", padx=8, pady=(8, 0), before=lbl.master.winfo_children()[1])
            else:
                lbl.pack_forget()

    def _lock_note(self, tab: tk.Frame) -> None:
        self._lock_notes.append(tk.Label(tab, text="ĐANG CHẠY AUTO — KHÓA THAO TÁC TAY", bg=ORANGE, fg="white",
                                         font=("Segoe UI", 11, "bold"), pady=5))

    def _led(self, parent: tk.Widget, code: str, text: str, **kw) -> tk.Label:
        lbl = tk.Label(parent, text=text, bg=OFF, fg=INK, font=("Segoe UI", 9), pady=3, **kw)
        self._leds.setdefault(code, []).append(lbl)
        return lbl

    def _build_ui(self) -> None:
        self._build_connection_bar()

        tk.Label(self.root, textvariable=self.var_msg, bg=BG, fg=MUTED, font=("Segoe UI", 9), anchor="w").pack(
            side="bottom", fill="x", padx=12, pady=(0, 6)
        )
        nb = ttk.Notebook(self.root)
        nb.pack(fill="both", expand=True, padx=10, pady=6)
        for title, builder in (("Vận hành", self._build_run_tab), ("Chỉnh tay", self._build_manual_tab),
                               ("Kiểm tra", self._build_io_tab)):
            tab = tk.Frame(nb, bg=BG)
            nb.add(tab, text=title)
            builder(tab)

    def _build_connection_bar(self) -> None:
        bar = tk.Frame(self.root, bg=INK)
        bar.pack(fill="x")
        row = tk.Frame(bar, bg=INK)
        row.pack(fill="x", padx=12, pady=8)
        tk.Label(row, text="AVI5", bg=INK, fg="white", font=("Segoe UI", 15, "bold")).pack(side="left", padx=(0, 16))

        cb = ttk.Combobox(row, textvariable=self.var_mode, values=["TCP", "RTU", "SIM"], state="readonly", width=5)
        cb.pack(side="left", padx=(0, 8))
        cb.bind("<<ComboboxSelected>>", lambda _e: self._on_mode_change())

        self.frm_link = tk.Frame(row, bg=INK)
        self.frm_link.pack(side="left")
        self.frm_tcp = tk.Frame(self.frm_link, bg=INK)
        ttk.Entry(self.frm_tcp, textvariable=self.var_ip, width=15).pack(side="left")
        self.frm_rtu = tk.Frame(self.frm_link, bg=INK)
        ttk.Entry(self.frm_rtu, textvariable=self.var_com, width=8).pack(side="left")
        self.frm_sim = tk.Frame(self.frm_link, bg=INK)
        tk.Label(self.frm_sim, text="Vision", bg=INK, fg="#cbd5e1").pack(side="left", padx=(0, 4))
        cbv = ttk.Combobox(self.frm_sim, textvariable=self.var_sim_vision, values=list(SIM_VISION),
                           state="readonly", width=16)
        cbv.pack(side="left")
        cbv.bind("<<ComboboxSelected>>", lambda _e: self._on_sim_vision())

        self._button(row, "⚙", GRAY, self._toggle_advanced, pady=0).pack(side="left", padx=8)

        self.lbl_dot = tk.Label(row, text="●", bg=INK, fg=MUTED, font=("Segoe UI", 16))
        self.lbl_dot.pack(side="right", padx=(8, 0))
        self.btn_disconnect = self._button(row, "Ngắt", GRAY, self._disconnect, state="disabled")
        self.btn_disconnect.pack(side="right", padx=(6, 0))
        self.btn_connect = self._button(row, "Kết nối", BLUE, self._connect)
        self.btn_connect.pack(side="right")

        # Thông số ít dùng, ẩn sau nút ⚙
        self.frm_adv = tk.Frame(bar, bg=INK)
        for text, var, width in (("Port", self.var_port, 6), ("Trạm", self.var_unit, 4), ("Baud", self.var_baud, 8)):
            tk.Label(self.frm_adv, text=text, bg=INK, fg="#cbd5e1").pack(side="left", padx=(12, 4))
            ttk.Entry(self.frm_adv, textvariable=var, width=width).pack(side="left")
        tk.Checkbutton(self.frm_adv, text="Đảo word", variable=self.var_swap_words, bg=INK, fg="#cbd5e1",
                       selectcolor=INK, activebackground=INK).pack(side="left", padx=12)

    def _toggle_advanced(self) -> None:
        if self.frm_adv.winfo_ismapped():
            self.frm_adv.pack_forget()
        else:
            self.frm_adv.pack(fill="x", pady=(0, 8))

    def _on_sim_vision(self) -> None:
        if self.controller and isinstance(self.controller.client, LadderSimClient):
            self.controller.client.set_vision(SIM_VISION[self.var_sim_vision.get()])
            self._log(f"Vision: {self.var_sim_vision.get()}")

    def _on_mode_change(self) -> None:
        frames = {"TCP": self.frm_tcp, "RTU": self.frm_rtu, "SIM": self.frm_sim}
        for frame in frames.values():
            frame.pack_forget()
        frames[self.var_mode.get()].pack(side="left")

    # --- Tab Vận hành --------------------------------------------------
    def _build_run_tab(self, parent: tk.Frame) -> None:
        self.lbl_state = tk.Label(parent, textvariable=self.var_state, bg=GRAY, fg="white",
                                  font=("Segoe UI", 24, "bold"), pady=16)
        self.lbl_state.pack(fill="x", padx=8, pady=(8, 6))
        tk.Label(parent, textvariable=self.var_steps, bg=BG, fg=MUTED, font=("Segoe UI", 10)).pack()
        # Hướng dẫn về gốc: chỉ hiện khi máy chưa về gốc, đặt dưới cùng
        self.lbl_hint = tk.Label(parent, bg="#fef3c7", fg="#92400e", font=("Segoe UI", 11, "bold"),
                                 justify="left", anchor="w", padx=14, pady=8)

        btns = tk.Frame(parent, bg=BG)
        btns.pack(fill="x", padx=4, pady=8)
        for col, (text, color, cmd) in enumerate((("▶  START", GREEN, self._cmd_start),
                                                   (RESET_TEXT, ORANGE, None),
                                                   ("■  DỪNG KHẨN", RED, self._cmd_emg))):
            btns.columnconfigure(col, weight=1, uniform="b")
            btn = self._button(btns, text, color, cmd, size=15, pady=22)
            btn.grid(row=0, column=col, sticky="ew", padx=4)
            if cmd is None:  # Reset: nhấn giữ
                self.btn_reset = btn
                btn.bind("<ButtonPress-1>", lambda _e: self._start_reset())
                btn.bind("<ButtonRelease-1>", lambda _e: self._stop_reset())
                btn.bind("<Leave>", lambda _e: self._stop_reset())

        info = tk.Frame(parent, bg=BG)
        info.pack(fill="x", padx=4, pady=4)
        for col, (title, var) in enumerate((("Băng chuyển", self.var_transfer_pos),
                                            ("Camera", self.var_camera_pos), ("Vision", self.var_vision))):
            info.columnconfigure(col, weight=1, uniform="i")
            card = self._card(info, title)
            card.grid(row=0, column=col, sticky="nsew", padx=4)
            tk.Label(card.body, textvariable=var, bg=CARD, fg=INK, font=("Segoe UI", 20, "bold")).pack(pady=6)

        link = self._card(parent, "Liên động")
        link.pack(fill="x", padx=8, pady=4)
        self._link_lamps: dict[str, tk.Label] = {}
        for col, (key, text) in enumerate((("prev", "Gọi máy trước"), ("line1", "Máy sau L1 cần hàng"),
                                           ("line2", "Line 2 chờ hàng"))):
            link.body.columnconfigure(col, weight=1, uniform="l")
            lamp = tk.Label(link.body, text=text, bg=OFF, fg=INK, font=("Segoe UI", 11, "bold"), pady=10)
            lamp.grid(row=0, column=col, sticky="ew", padx=4)
            self._link_lamps[key] = lamp

    # --- Tab Chỉnh tay -------------------------------------------------
    def _build_manual_tab(self, parent: tk.Frame) -> None:
        self._lock_note(parent)
        axes = tk.Frame(parent, bg=BG)
        axes.pack(fill="x", padx=4, pady=(8, 4))
        for col, (axis, (title, sensors)) in enumerate(AXES.items()):
            axes.columnconfigure(col, weight=1, uniform="a")
            card = self._card(axes, title)
            card.grid(row=0, column=col, sticky="nsew", padx=4)
            pos = self.var_transfer_pos if axis == "transfer" else self.var_camera_pos
            tk.Label(card.body, textvariable=pos, bg=CARD, fg=INK, font=("Consolas", 20, "bold")).pack()
            leds = tk.Frame(card.body, bg=CARD)
            leds.pack(fill="x", pady=4)
            for code, text in zip(sensors, ("−", "Home", "+")):
                self._led(leds, code, text).pack(side="left", expand=True, fill="x", padx=2)
            jog = tk.Frame(card.body, bg=CARD)
            jog.pack(fill="x", pady=(4, 0))
            for text, key in (("◀", f"{axis}_neg"), ("▶", f"{axis}_pos")):
                btn = self._lockable(self._button(jog, text, BLUE, size=16, pady=6))
                btn.pack(side="left", expand=True, fill="x", padx=2)
                self._bind_jog_button(btn, key)

        teach = self._card(parent, "Vị trí")
        teach.pack(fill="x", padx=8, pady=4)
        for row, (key, name) in enumerate(TEACH_ROWS):
            tk.Label(teach.body, text=name, bg=CARD, fg=INK, font=("Segoe UI", 10), width=14, anchor="w").grid(
                row=row, column=0, sticky="w", pady=2)
            self._lockable(ttk.Entry(teach.body, textvariable=self._teach_entries[key], width=12, justify="right",
                                     font=("Consolas", 11))).grid(row=row, column=1, padx=8)
            self._lockable_button(teach.body, "Ghi số", GRAY, lambda k=key, n=name: self._cmd_write_teach_value(k, n)).grid(
                row=row, column=2, padx=3, pady=2, sticky="ew")
            self._lockable_button(teach.body, "Lấy vị trí", ORANGE, lambda k=key, n=name: self._cmd_teach_point(k, n)).grid(
                row=row, column=3, padx=(24, 3), pady=2, sticky="ew")
            self._lockable_button(teach.body, "Chạy tới", BLUE, lambda k=key, n=name: self._cmd_goto_point(k, n)).grid(
                row=row, column=4, padx=3, pady=2, sticky="ew")

        speed = self._card(parent, "Tốc độ trục và thời gian")
        speed.pack(fill="x", padx=8, pady=4)
        axes = (("Transfer", self.var_auto_speed_in, self.var_auto_acc_in, self._cmd_write_auto_params),
                ("Camera", self.var_cam_speed_in, self.var_cam_acc_in, self._cmd_write_camera_params))
        for row, (name, var_speed, var_acc, command) in enumerate(axes):
            tk.Label(speed.body, text=name, bg=CARD, fg=INK, width=9, anchor="w").grid(row=row, column=0, pady=2)
            for col, (text, var) in enumerate((("Tốc độ (Hz)", var_speed), ("Tăng tốc (ms)", var_acc))):
                tk.Label(speed.body, text=text, bg=CARD, fg=INK).grid(row=row, column=1 + col * 2, padx=(0, 6))
                entry = ttk.Entry(speed.body, textvariable=var, width=10, justify="right")
                self._lockable(entry).grid(row=row, column=2 + col * 2, padx=(0, 20))
            self._lockable_button(speed.body, "Ghi", GREEN, command).grid(row=row, column=5)
        times = tk.Frame(speed.body, bg=CARD)
        times.grid(row=2, column=0, columnspan=6, sticky="w", pady=(4, 0))
        for text, var in zip(("Băng sau X26 (s)", "Băng lần 2 (s)", "Kẹp dài (s)"), self.var_times):
            tk.Label(times, text=text, bg=CARD, fg=INK).pack(side="left", padx=(0, 6))
            self._lockable(ttk.Entry(times, textvariable=var, width=6, justify="right")).pack(side="left", padx=(0, 18))
        self._lockable_button(times, "Ghi", GREEN, self._cmd_write_times).pack(side="left")

    def _bind_jog_button(self, btn: tk.Button, jog_key: str) -> None:
        btn.bind("<ButtonPress-1>", lambda _e, k=jog_key: self._start_jog(k))
        btn.bind("<ButtonRelease-1>", lambda _e, k=jog_key: self._stop_jog(k))
        btn.bind("<Leave>", lambda _e, k=jog_key: self._stop_jog(k) if self._active_jog == k else None)

    # --- Tab Kiểm tra --------------------------------------------------
    def _build_io_tab(self, parent: tk.Frame) -> None:
        self._lock_note(parent)
        act = self._card(parent, "Cơ cấu")
        act.pack(fill="x", padx=8, pady=(8, 4))
        c = lambda: self.controller  # noqa: E731
        rows = [
            ("Chặn", [("Vào", lambda: c().stopper_in()), ("Ra", lambda: c().stopper_out())]),
            ("Kẹp ngắn", [("Vào", lambda: c().clamp_short_in()), ("Ra", lambda: c().clamp_short_out())]),
            ("Kẹp dài", [("Vào", lambda: c().clamp_long_in()), ("Ra", lambda: c().clamp_long_out())]),
            ("Đèn", [("Bật", lambda: c().set_camera_light(True)), ("Tắt", lambda: c().set_camera_light(False))]),
            ("Băng tải", [(t, lambda m=m: c().conveyor_main(m)) for t, m in
                          (("Thuận", "fwd"), ("Nghịch", "rev"), ("Dừng", "stop"))]),
            ("Line 2", [(t, lambda m=m: c().conveyor_line2(m)) for t, m in
                        (("Thuận", "fwd"), ("Nghịch", "rev"), ("Dừng", "stop"))]),
        ]
        for i, (name, buttons) in enumerate(rows):
            r, col0 = i % 3, (i // 3) * 4
            tk.Label(act.body, text=name, bg=CARD, fg=INK, font=("Segoe UI", 10), width=9, anchor="w").grid(
                row=r, column=col0, sticky="w", padx=(0 if col0 == 0 else 30, 0))
            for k, (text, fn) in enumerate(buttons, start=1):
                self._lockable_button(act.body, text, GRAY, lambda f=fn, d=f"{name}: {text}": self._cmd_actuator(f, d),
                             width=5).grid(row=r, column=col0 + k, padx=2, pady=2)

        io = tk.Frame(parent, bg=BG)
        io.pack(fill="both", expand=True, padx=4, pady=4)
        for col, (title, points, names) in enumerate((("Ngõ vào", INPUT_MAP, IN_NAMES),
                                                       ("Ngõ ra", OUTPUT_MAP, OUT_NAMES))):
            io.columnconfigure(col, weight=1, uniform="io")
            card = self._card(io, title)
            card.grid(row=0, column=col, sticky="nsew", padx=4)
            per_col = (len(points) + 1) // 2
            for i, code in enumerate(points):
                card.body.columnconfigure(i // per_col, weight=1, uniform="c")
                self._led(card.body, code, names.get(code, code)).grid(
                    row=i % per_col, column=i // per_col, sticky="ew", padx=2, pady=1)

    # ------------------------------------------------------------------
    # Kết nối & Polling
    # ------------------------------------------------------------------
    def _connect(self, quiet: bool = False) -> None:
        if self.controller and self.controller.is_connected:
            return
        try:
            mode = self.var_mode.get()
            unit_id = int(self.var_unit.get().strip())
            swap = self.var_swap_words.get()
            if mode == "TCP":
                host = self.var_ip.get().strip()
                port = int(self.var_port.get().strip())
                client = XinjeModbusTCPClient(host=host, port=port, unit_id=unit_id, timeout=2.0, swap_words=swap)
                label = host
            elif mode == "RTU":
                com = self.var_com.get().strip()
                baud = int(self.var_baud.get().strip())
                client = XinjeModbusRTUClient(
                    port=com, baudrate=baud, parity=DEFAULT_PARITY,
                    stopbits=DEFAULT_STOPBITS, unit_id=unit_id, swap_words=swap,
                )
                label = com
            else:
                client = LadderSimClient(swap_words=swap)
                client.set_vision(SIM_VISION[self.var_sim_vision.get()])
                label = "mô phỏng"

            ctrl = Avi5Controller(client)
            ctrl.connect()
        except Exception as exc:
            self._log(f"LỖI kết nối: {exc}")
            if not quiet:
                messagebox.showerror("Lỗi kết nối PLC", str(exc))
            return

        self.controller = ctrl
        self.logger = MachineLogger(prefix="mo_phong_" if mode == "SIM" else "")
        self._shown.clear()
        self.lbl_dot.configure(fg="#22c55e")
        self.btn_connect.configure(state="disabled")
        self.btn_disconnect.configure(state="normal")
        self._log(f"Đã kết nối {label}")

        self._poll_stop.clear()
        self._cmd_queue = queue.Queue()
        self._cmd_thread = threading.Thread(target=self._cmd_loop, daemon=True)
        self._cmd_thread.start()
        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._poll_thread.start()

    def _cmd_loop(self) -> None:
        while True:
            item = self._cmd_queue.get()
            if item is None:
                break
            fn, desc = item
            try:
                fn()
                if desc is not None:
                    self._ui_queue.put(("log", desc))
            except Exception as exc:
                self._ui_queue.put(("log", f"LỖI [{desc}]: {exc}"))

    def _disconnect(self) -> None:
        if self.controller is not None:
            self.logger.stop("HMI ngắt kết nối khi đang xử lý")
        self._poll_stop.set()
        self._active_jog = None
        self._last_status = None
        # Xả hàng đợi lệnh và dừng worker thread
        try:
            while True:
                self._cmd_queue.get_nowait()
        except queue.Empty:
            pass
        if self._cmd_thread is not None and self._cmd_thread.is_alive():
            self._cmd_queue.put(None)
            self._cmd_thread.join(timeout=1.0)
        self._cmd_thread = None
        if self.controller is not None:
            try:
                self.controller.disconnect()
            except Exception as exc:
                self._log(f"Lỗi khi ngắt kết nối: {exc}")
            self.controller = None
        self._set_locked(False)
        self.lbl_dot.configure(fg=MUTED)
        self.lbl_hint.pack_forget()
        self.var_state.set("CHƯA KẾT NỐI")
        self.lbl_state.configure(bg=GRAY)
        self.var_steps.set("")
        self.btn_connect.configure(state="normal")
        self.btn_disconnect.configure(state="disabled")
        self._log("Đã ngắt")

    def _poll_loop(self) -> None:
        err_count = 0
        while not self._poll_stop.is_set():
            ctrl = self.controller
            if ctrl is None or not ctrl.is_connected:
                break
            try:
                st = ctrl.read_status()
                err_count = 0
                self._ui_queue.put(("status", st))
            except Exception as exc:
                err_count += 1
                self._ui_queue.put(("log", f"Lỗi đọc trạng thái ({err_count}): {exc}"))
                if err_count >= 3:
                    self._ui_queue.put(("lost", str(exc)))
                    break
            time.sleep(0.12)

    def _drain_ui_queue(self) -> None:
        try:
            while True:
                kind, payload = self._ui_queue.get_nowait()
                if kind == "status":
                    self._apply_status(payload)  # type: ignore[arg-type]
                    if self.controller is not None:
                        self.logger.update(payload)
                        if self.logger.warning:
                            self._log(self.logger.warning)
                elif kind == "log":
                    self._log(str(payload))
                elif kind == "lost":
                    self._log(f"Mất kết nối PLC: {payload}")
                    self.logger.error("Mất kết nối PLC", detail=str(payload))
                    self._disconnect()
        except queue.Empty:
            pass
        self.root.after(80, self._drain_ui_queue)

    @staticmethod
    def _home_hint(st: MachineStatus) -> str:
        """Việc người vận hành cần làm để về gốc ("" nếu đã về gốc hoặc đang Auto)."""
        if st.homed or st.step_main:
            return ""
        blockers = []
        if not (st.inputs.get("X13") and st.inputs.get("X15")):
            blockers.append("Hai xi lanh kẹp phải mở (tab Kiểm tra: Kẹp ngắn / Kẹp dài → Ra)")
        if st.inputs.get("X24") or st.inputs.get("X25"):
            blockers.append("Lấy hàng khỏi đầu vào và đầu ra băng tải")
        if st.homing_m1:
            return "\n".join(["Đang về gốc, đứng ngoài vùng chuyển động"] + [f"• Đang chờ: {b}" for b in blockers])
        if st.reset_m22 and st.emg_hw_ok:
            return "Đang giữ RESET: đủ 5 giây sẽ về gốc, đứng ngoài vùng chuyển động"
        lines = ["CÁCH VỀ GỐC",
                 "1. Nhả nút dừng khẩn" + ("" if st.emg_hw_ok else "  ← đang nhấn"),
                 "2. Đảm bảo không có người, vật trong vùng chuyển động",
                 "3. Nhấn GIỮ RESET đủ 5 giây (nhả sớm sẽ không về gốc)"]
        return "\n".join(lines + [f"• {b}" for b in blockers])

    def _apply_status(self, st: MachineStatus) -> None:
        self._last_status = st
        self.var_transfer_pos.set(f"{st.transfer_pos:,}")
        self.var_camera_pos.set(f"{st.camera_pos:,}")
        self.var_vision.set({0: "—", 1: "Line 1", 2: "Line 2", 3: "Chụp lại"}.get(st.vision_result, "Lỗi"))

        self._set_locked(st.step_main != 0)
        group = st.step_main // 10
        if not st.emg_hw_ok:
            state, color = "NÚT DỪNG KHẨN", RED
        elif st.vision_err_m11:
            state, color = "LỖI CAMERA", RED
        elif st.emg_m20:
            state, color = "DỪNG KHẨN", RED
        elif st.homing_m1:
            state, color = "ĐANG VỀ GỐC", ORANGE
        elif group in STEP_GROUPS:
            state, color = STEP_GROUPS[group].upper(), GREEN
        elif not st.homed:
            state, color = "CHƯA VỀ GỐC", ORANGE
        else:
            state, color = "DỪNG", GRAY
        self.var_state.set(state)
        self.lbl_state.configure(bg=color)
        self.var_steps.set(f"Bước {st.step_main}  ·  Line 2: {st.step_line2}" if st.step_main else "")

        hint = self._home_hint(st)
        if hint:
            self.lbl_hint.configure(text=hint)
            self.lbl_hint.pack(fill="x", padx=8, pady=(8, 0))  # cuối tab, để các nút không bị đẩy
        else:
            self.lbl_hint.pack_forget()

        # Ô nhập chỉ cập nhật khi giá trị trong PLC đổi, để không đè lúc đang gõ
        values = {
            "t1": st.teach_t1, "t2": st.teach_t2, "t3": st.teach_t3, "c1": st.teach_c1, "c2": st.teach_c2,
            "speed": st.transfer_auto_speed, "acc": st.transfer_auto_acc,
            "cam_speed": st.camera_auto_speed, "cam_acc": st.camera_auto_acc,
            "time0": st.time_after_x26 / 10, "time1": st.time_second_pass / 10, "time2": st.time_long_clamp / 10,
        }
        entries = dict(self._teach_entries, speed=self.var_auto_speed_in, acc=self.var_auto_acc_in,
                       cam_speed=self.var_cam_speed_in, cam_acc=self.var_cam_acc_in,
                       **{f"time{i}": var for i, var in enumerate(self.var_times)})
        for key, val in values.items():
            if self._shown.get(key) != val:
                self._shown[key] = val
                entries[key].set(str(val))

        links = {"prev": st.outputs.get("Y20"), "line1": st.inputs.get("X30"), "line2": st.line2_ready}
        for key, lamp in self._link_lamps.items():
            lamp.configure(bg="#4ade80" if links[key] else OFF)

        for code, val in {**st.inputs, **st.outputs}.items():
            on_color = "#fbbf24" if code.startswith("Y") else "#4ade80"
            for lbl in self._leds.get(code, []):
                lbl.configure(bg=on_color if val else OFF)

    # ------------------------------------------------------------------
    # Lệnh điều khiển
    # ------------------------------------------------------------------
    def _require_connected(self) -> Avi5Controller | None:
        if self.controller is None or not self.controller.is_connected:
            self._log("Chưa kết nối")
            return None
        return self.controller

    def _run_async(self, fn: Callable[[], None], desc: str | None) -> None:
        if self._require_connected() is None:
            return
        self._cmd_queue.put((fn, desc))

    def _start_jog(self, key: str) -> None:
        ctrl = self._require_connected()
        if ctrl is None or self._locked:
            return
        if self._last_status is not None and self._last_status.emg_active:
            self._log("Đang dừng khẩn, không chạy tay được")
        self._active_jog = key
        fn = getattr(ctrl, f"jog_{key}")
        self._run_async(lambda: fn(True), None)
        self.root.after(int(JOG_HEARTBEAT_S * 1000), lambda: self._jog_heartbeat(key))

    def _jog_heartbeat(self, key: str) -> None:
        ctrl = self.controller
        if self._active_jog != key or ctrl is None or not ctrl.is_connected:
            return
        # Gửi từ vòng lặp GUI: GUI treo hoặc mất kết nối thì PLC tự dừng jog
        self._cmd_queue.put((ctrl.jog_heartbeat, None))
        self.root.after(int(JOG_HEARTBEAT_S * 1000), lambda: self._jog_heartbeat(key))

    def _stop_jog(self, key: str) -> None:
        if self._active_jog == key:
            self._active_jog = None
        ctrl = self.controller
        if ctrl is None or not ctrl.is_connected:
            return
        fn = getattr(ctrl, f"jog_{key}")
        self._run_async(lambda: fn(False), None)

    def _cmd_actuator(self, fn: Callable[[], None], desc: str) -> None:
        if self._last_status is not None and self._last_status.step_main:
            self._log("Máy đang chạy, không thử cơ cấu được")
            return
        self._run_async(fn, desc)

    def _cmd_stop_all_jog(self) -> None:
        self._active_jog = None
        ctrl = self._require_connected()
        if ctrl is not None:
            self._run_async(ctrl.stop_all_jog, "Dừng chạy tay")

    def _cmd_emg(self) -> None:
        self._active_jog = None
        ctrl = self._require_connected()
        if ctrl is not None:
            self._run_async(ctrl.trigger_emg, "Dừng khẩn")

    def _cmd_start(self) -> None:
        ctrl = self._require_connected()
        if ctrl is None:
            return
        st = self._last_status
        if st is not None and not st.step_main:
            reason = ("Đang dừng khẩn, nhấn Reset" if st.emg_active else
                      "Chưa về gốc, làm theo hướng dẫn màu vàng" if not st.homed else
                      "Chưa lấy đủ vị trí (tab Chỉnh tay)" if not st.taught else "")
            if reason:
                self._log(reason)
                return
        self._run_async(ctrl.press_start, "Start")

    def _start_reset(self) -> None:
        ctrl = self._require_connected()
        if ctrl is None:
            return
        self._active_jog = "reset"  # dùng chung heartbeat với jog
        self._run_async(ctrl.press_reset, "Reset")
        self.root.after(int(JOG_HEARTBEAT_S * 1000), lambda: self._jog_heartbeat("reset"))
        self._reset_countdown(time.monotonic())

    def _reset_countdown(self, started: float) -> None:
        st = self._last_status
        if self._active_jog != "reset" or st is None or st.homed or st.step_main:
            return
        left = 5 - (time.monotonic() - started)
        self.btn_reset.configure(text=f"Giữ… {left:.0f}s" if left > 0.5 else "Đang về gốc")
        self.root.after(100, lambda: self._reset_countdown(started))

    def _stop_reset(self) -> None:
        self.btn_reset.configure(text=RESET_TEXT)
        if self._active_jog != "reset":
            return
        self._active_jog = None
        if self.controller is not None and self.controller.is_connected:
            self._run_async(self.controller.release_reset, None)

    def _cmd_teach_point(self, key: str, name: str) -> None:
        ctrl = self._require_connected()
        if ctrl is not None:
            self._run_async(lambda: ctrl.teach_point(key), f"Lấy vị trí: {name}")

    def _cmd_goto_point(self, key: str, name: str) -> None:
        ctrl = self._require_connected()
        if ctrl is not None:
            self._run_async(lambda: ctrl.goto_point(key), f"Chạy tới: {name}")

    def _cmd_write_teach_value(self, key: str, label: str) -> None:
        ctrl = self._require_connected()
        if ctrl is None:
            return
        try:
            val = int(self._teach_entries[key].get().replace(",", "").strip())
        except ValueError:
            messagebox.showerror("Sai số", f"{label}: nhập số nguyên")
            return
        self._run_async(lambda: ctrl.write_teach_value(key, val), f"Ghi {label}: {val:,}")

    def _cmd_write_auto_params(self) -> None:
        self._write_speed("transfer", self.var_auto_speed_in, self.var_auto_acc_in)

    def _cmd_write_camera_params(self) -> None:
        self._write_speed("camera", self.var_cam_speed_in, self.var_cam_acc_in)

    def _write_speed(self, axis: str, var_speed: tk.StringVar, var_acc: tk.StringVar) -> None:
        ctrl = self._require_connected()
        if ctrl is None:
            return
        try:
            speed = int(var_speed.get().replace(",", "").strip())
            acc = int(var_acc.get().replace(",", "").strip())
            if speed <= 0 or acc <= 0:
                raise ValueError
        except ValueError:
            messagebox.showerror("Sai số", "Nhập số nguyên lớn hơn 0")
            return
        write = ctrl.write_transfer_auto_params if axis == "transfer" else ctrl.write_camera_auto_params
        self._run_async(lambda: write(speed, acc), f"Ghi tốc độ {axis}: {speed:,} Hz, {acc:,} ms")

    def _cmd_write_times(self) -> None:
        ctrl = self._require_connected()
        if ctrl is None:
            return
        try:
            values = [float(v.get().replace(",", ".").strip()) for v in self.var_times]
            if not all(0.1 <= v <= 60 for v in values):
                raise ValueError
        except ValueError:
            messagebox.showerror("Sai số", "Nhập thời gian từ 0.1 đến 60 giây")
            return
        self._run_async(lambda: ctrl.write_cycle_times(*values),
                        "Ghi thời gian: {:g}s, {:g}s, {:g}s".format(*values))

    def _on_focus_out(self, event: tk.Event) -> None:
        if event.widget is self.root and self._active_jog == "reset":
            self._stop_reset()
        elif event.widget is self.root and self._active_jog is not None:
            self._cmd_stop_all_jog()

    def _on_close(self) -> None:
        self._disconnect()
        self.root.destroy()

    def _log(self, msg: str) -> None:
        self.var_msg.set(f"{datetime.now():%H:%M:%S}  {msg}")


def run_gui(auto_sim: bool = False) -> None:
    root = tk.Tk()
    Avi5GUI(root, auto_sim=auto_sim)
    root.mainloop()
