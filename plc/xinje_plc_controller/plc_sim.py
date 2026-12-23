"""PLC mô phỏng: đọc và chạy đúng ladder trong file .xdp, kèm mô hình máy giả.

Không phải trình mô phỏng của Xinje: chỉ hỗ trợ các lệnh có trong chương trình này.
  Ladder  - giải mã file .xdp thành mạng tiếp điểm
  PLC     - quét vòng, bộ nhớ, timer, phát xung 2 trục
  Machine - xi lanh, băng tải, sản phẩm, vision trả D110
  LadderSimClient - cho HMI/CLI kết nối như một PLC thật
"""
from __future__ import annotations

import html
import re
import threading
import time
import zipfile
from pathlib import Path

from plc_map import MODBUS_BASE_HD, MODBUS_BASE_HSD, MODBUS_BASE_M, MODBUS_BASE_X, MODBUS_BASE_Y
from xinje_modbus import BaseXinjeClient, _i32_to_u16_pair, _u16_pair_to_i32

DEFAULT_PROGRAM = Path(__file__).resolve().parent.parent / "PLC1.xdp"
SCAN_S = 0.01
AXES = {"Y0": ("HSD0", "SM1000"), "Y1": ("HSD4", "SM1020")}


class Ladder:
    def __init__(self, path: Path = DEFAULT_PROGRAM) -> None:
        with zipfile.ZipFile(path) as z:
            info = next(i for i in z.infolist() if i.orig_filename.endswith("ladnodes_instlist.xmd"))
            xml = z.read(info).decode("utf-8-sig")

        def block(tag):
            body = re.search(f"<{tag}>(.*?)</{tag}>", xml, re.S).group(1).strip()
            return {int(r): rest for r, rest in (line.strip().split(":", 1) for line in body.splitlines())}

        parent: dict = {}

        def find(n):
            while parent.setdefault(n, n) != n:
                parent[n] = parent[parent[n]]
                n = parent[n]
            return n

        def wire(a, b):
            parent[find(a)] = find(b)

        def vertical(r, c, flags):
            if flags & 2:
                wire((r, c), (r + 1, c))

        for r, rest in block("CompressLines").items():
            vals = rest.strip(",").split(",")
            for c, v in zip(map(int, vals[::2]), map(int, vals[1::2])):
                if v >= 10:
                    wire((r, c), (r, c + 1))
                    v -= 10
                vertical(r, c, v)

        contacts, outputs = [], []
        for r, rest in sorted(block("CompressLadNodes").items()):
            cells = re.findall(r"(?:^|,)(\d+),(\d+),(\d+),([A-Z_][^,]*)", html.unescape(rest))
            for c, flags, ty, text in ((int(a), int(b), int(t), x) for a, b, t, x in cells):
                text = text.replace("\t", " ").split(";")[0]
                vertical(r, c, flags)
                if c == 11:
                    outputs.append((r, text.split()))
                elif ty in (5, 9, 34, 38):  # ô thứ 2 của lệnh so sánh
                    wire((r, c), (r, c + 1))
                else:
                    contacts.append(((r, c), text.split()))
        self.rail = {find(n) for n in list(parent) if n[1] == 0} | {find((r, 0)) for (r, c), _ in contacts if c == 0}
        self.inputs: dict = {}
        for (r, c), words in contacts:
            self.inputs.setdefault(find((r, c + 1)), []).append((find((r, c)), (r, c), words))
        self.outputs = [(r, words, find((r, 11))) for r, words in outputs]


class PLC:
    def __init__(self, path: Path = DEFAULT_PROGRAM) -> None:
        self.ladder = Ladder(path)
        self.mem: dict[str, int] = {"is_Manual": 1, "X20": 1, "SM0": 1, "SM400": 1}
        self.edge: dict = {}
        self.timers: dict[str, list[float]] = {}  # tên -> [đã chạy, đặt]
        self.moves: dict[str, list] = {}  # "Y0" -> [đích | None, Hz, thời gian tối thiểu, lệnh phát]
        self.targets: list[tuple[str, int]] = []  # nhật ký đích DRVA (dùng khi so sánh)
        self.scan_count = 0

    def get(self, name: str) -> int:
        if name[0] == "K":
            return int(name[1:])
        return self.mem.get(name, 0)

    # -- một vòng quét ------------------------------------------------------
    def scan(self, dt: float = SCAN_S) -> None:
        self.dt = dt
        self.cache: dict = {}
        for row, words, node in self.ladder.outputs:
            self._execute(row, words, self._power(node, set()))
        self._move_axes(dt)
        self.scan_count += 1

    def _power(self, node, seen) -> bool:
        if node in self.ladder.rail:
            return True
        seen = seen | {node}
        result = False
        for src, cell, words in self.ladder.inputs.get(node, ()):
            if src in seen:
                continue
            power = self._power(src, seen)
            if cell not in self.cache:
                self.cache[cell] = self._contact(cell, words, power)
            result |= power and self.cache[cell]
        return result

    def _rising(self, key, value: bool, falling: bool = False) -> bool:
        old = self.edge.get(key, False)
        self.edge[key] = value
        return (old and not value) if falling else (value and not old)

    def _contact(self, cell, words, power: bool) -> bool:
        op = words[0]
        if op.endswith("MEP"):
            return self._rising(cell, power)
        m = re.fullmatch(r"D?(?:LD|AND|OR)(=|<>)", op)
        if m:
            equal = self.get(words[1]) == self.get(words[2])
            return equal if m[1] == "=" else not equal
        value = bool(self.get(words[1]))
        if op in ("LDP", "ORP", "ANDP"):
            return self._rising(cell, value)
        if op in ("LDF", "ORF", "ANDF"):
            return self._rising(cell, value, falling=True)
        return not value if op in ("LDI", "ANI", "ORI") else value

    def _set_bit(self, name: str, on: bool) -> None:
        if "." in name:
            reg, bit = name.split(".")
            value = self.get(reg)
            self.mem[reg] = value | (1 << int(bit)) if on else value & ~(1 << int(bit))
        else:
            self.mem[name] = int(on)

    def _execute(self, row: int, words: list[str], on: bool) -> None:
        op, args = words[0], words[1:]
        key = ("out", row)
        if op == "TMR":
            name, preset = args[0], self.get(args[1]) * int(args[2][1:]) / 1000.0
            elapsed = self.timers.get(name, [0.0, preset])[0] + self.dt if on else 0.0
            self.timers[name] = [elapsed, preset]
            self.mem[name] = int(on and elapsed >= preset)
        elif op == "PLSF":
            freq, port = int(args[0][1:]), args[2]
            move = self.moves.get(port)
            if on and (move is None or move[3] == key):
                self.moves[port] = [None, freq, 0.0, key]
            elif not on and move and move[3] == key:
                del self.moves[port]
        elif op in ("DRVA", "ZRN"):
            if not self._rising(key, on):
                return
            port = args[3] if op == "DRVA" else args[1]
            if port in self.moves:
                return
            if op == "DRVA":
                target, freq = self.get(args[0]), self.get(args[1])
                self.targets.append((port, target))
                if target != self.get(AXES[port][0]):
                    self.moves[port] = [target, freq, 0.0, key]
            else:
                self.moves[port] = [0, 50000, 0.2, key]
        elif not on:
            return
        elif op in ("SET", "RST"):
            self._set_bit(args[0], op == "SET")
        elif op in ("MOV", "DMOV"):
            self.mem[args[1]] = self.get(args[0])
        elif op == "ZRST":
            prefix = re.match(r"[A-Z]+", args[0])[0]
            base = 8 if prefix in ("X", "Y") else 10
            first, last = (int(a[len(prefix):], base) for a in args)
            for i in range(first, last + 1):
                self.mem[prefix + (f"{i:o}" if base == 8 else str(i))] = 0
        elif op == "STOP":
            self.moves.pop(args[0], None)
        else:
            raise ValueError(f"Chưa mô phỏng lệnh {op}")

    def _move_axes(self, dt: float) -> None:
        for port, (pos_name, busy) in AXES.items():
            move = self.moves.get(port)
            if move:
                target, freq, minimum, _ = move
                pos, step = self.get(pos_name), freq * dt
                if target is None:
                    pos += round(step)
                else:
                    move[2] = minimum - dt
                    pos = target if abs(target - pos) <= abs(step) else pos + round(step if target > pos else -step)
                    if pos == target and move[2] <= 0:
                        del self.moves[port]
                self.mem[pos_name] = pos
            self.mem[busy] = int(port in self.moves)


class Machine:
    """Phần cơ khí giả. vision: danh sách kết quả D110 trả lần lượt (hết thì lặp số cuối)."""

    CYLINDERS = (("Y10", "X10"), ("Y11", "X11"), ("Y12", "X12"), ("Y13", "X13"), ("Y14", "X14"), ("Y15", "X15"))
    PAIRS = {"X10": "X11", "X12": "X13", "X14": "X15"}

    def __init__(self, plc: PLC, vision=(1,), repeat_vision: bool = False) -> None:
        self.plc = plc
        self.vision = list(vision)
        self.repeat_vision = repeat_vision
        self.shots = 0
        self.part: float | None = None  # vị trí trên băng chính 0..100
        self.part2: float | None = None  # băng line 2
        self.wait = {"vision": 0.0, "supply": 0.0, "take": 0.0}
        self.moving: dict[str, float] = {}
        self.last_m0 = 0
        self.intruder = False  # True = người/vật lạ che cảm biến an toàn
        self.passed_end = False
        self.stuck_x3 = False  # True = cảm biến X3 không báo
        plc.mem.update({"X10": 1, "X13": 1, "X15": 1, "X27": 1, "X30": 1})
        # Máy giả đã được teach đủ vị trí
        plc.mem.update({"HD22": 100000, "HD24": 2350000, "HD30": 10000, "HD32": 15000})

    def _after(self, name: str, on: bool, delay: float, dt: float) -> bool:
        self.wait[name] = self.wait[name] + dt if on else 0.0
        return self.wait[name] >= delay

    def step(self, dt: float = SCAN_S) -> None:
        m = self.plc.mem
        get = self.plc.get
        opposite = {**self.PAIRS, **{v: k for k, v in self.PAIRS.items()}}
        for y, x in self.CYLINDERS:
            self.moving[y] = self.moving.get(y, 0.0) + dt if get(y) else 0.0
            if get(y) and self.moving[y] >= 0.3:
                m[x], m[opposite[x]] = 1, 0
            elif get(y):
                m[opposite[x]] = 0

        # Vision: trả D110 sau 0.5s kể từ khi M0 bật
        if get("M0") and not self.last_m0:
            self.wait["vision"] = 0.0
        self.last_m0 = get("M0")
        if self._after("vision", bool(get("M0")) and not get("D110"), 0.5, dt):
            index = self.shots % len(self.vision) if self.repeat_vision else min(self.shots, len(self.vision) - 1)
            m["D110"] = self.vision[index]
            self.shots += 1

        # Băng chính: máy trước đẩy hàng vào khi Y20 bật
        if self._after("supply", bool(get("Y20")) and self.part is None, 1.0, dt):
            self.part, self.passed_end = 0.0, False
        if self.part is not None and get("Y24"):
            self.part += (-15 if get("Y25") else 15) * dt
            # Hết băng ở 100; sản phẩm còn đi qua cảm biến an toàn đầu ra tới 125
            if self.part > 100 and not self.passed_end:
                self.passed_end = True
                if get("HSD0") == get("HD24"):
                    self.part2 = 0.0
            if self.part > 125:
                self.part = None
            elif self.part < 0 and get("Y25"):
                self.part = None
        # Băng line 2
        if self.part2 is not None and get("Y16"):
            self.part2 = min(100.0, self.part2 + 30 * dt)
        if self._after("take", self.part2 is not None and self.part2 >= 80 and not get("Y16"), 3.0, dt):
            self.part2 = None

        p, q = self.part, self.part2
        m["X24"] = int(p is not None and p < 15)
        m["X26"] = int(p is not None and 30 <= p < 75)
        m["X25"] = int(p is not None and 85 <= p <= 100)
        m["X27"] = int(not (self.intruder or (p is not None and p >= 95)))
        m["X16"] = int(q is not None and q < 20)
        m["X17"] = int(q is not None and q >= 80)
        m["X0"] = int(abs(get("HSD0")) < 50)
        m["X5"] = int(abs(get("HSD4")) < 50)
        m["X3"] = int(not self.stuck_x3 and abs(get("HSD0") - get("HD20")) < 50)


class LadderSimClient(BaseXinjeClient):
    """Chạy PLC mô phỏng theo thời gian thực sau giao diện Modbus giả."""

    def __init__(self, path: Path = DEFAULT_PROGRAM, swap_words: bool = False) -> None:
        super().__init__(swap_words=swap_words)
        self.path = Path(path)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.plc = PLC(self.path)
        self.machine = Machine(self.plc, vision=(1, 2, 3, 1), repeat_vision=True)
        self.tick()

    @property
    def is_connected(self) -> bool:
        return self._thread is not None

    def tick(self, seconds: float = SCAN_S) -> None:
        for _ in range(max(1, round(seconds / SCAN_S))):
            with self._lock:
                self.machine.step()
                self.plc.scan()

    def connect(self) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        self._thread = None

    def _run(self) -> None:
        due = time.monotonic()
        while not self._stop.is_set():
            behind = time.monotonic() - due
            if behind < 0:
                time.sleep(-behind)
            elif behind > 0.5:
                due = time.monotonic()
            self.tick()
            due += SCAN_S

    # -- giao diện giống client Modbus ---------------------------------------
    def set_vision(self, results, repeat: bool = True) -> None:
        with self._lock:
            self.machine.vision, self.machine.repeat_vision, self.machine.shots = list(results), repeat, 0

    @staticmethod
    def _coil(address: int) -> str:
        if MODBUS_BASE_Y <= address < MODBUS_BASE_Y + 0x1000:
            return f"Y{address - MODBUS_BASE_Y:o}"
        return f"M{address - MODBUS_BASE_M}"

    def read_coils(self, address: int, count: int) -> list[bool]:
        with self._lock:
            return [bool(self.plc.get(self._coil(address + i))) for i in range(count)]

    def read_discrete_inputs(self, address: int, count: int) -> list[bool]:
        with self._lock:
            return [bool(self.plc.get(f"X{address - MODBUS_BASE_X + i:o}")) for i in range(count)]

    def write_coil(self, address: int, value: bool) -> None:
        with self._lock:
            self.plc.mem[self._coil(address)] = int(value)

    def write_coils(self, address: int, values) -> None:
        with self._lock:
            for i, value in enumerate(values):
                self.plc.mem[self._coil(address + i)] = int(value)

    def _register(self, address: int) -> tuple[str, int | None]:
        """(tên, 0/1 cho word thấp/cao của thanh ghi 32 bit, None cho D 16 bit)."""
        for base, area in ((MODBUS_BASE_HSD, "HSD"), (MODBUS_BASE_HD, "HD")):
            if address >= base:
                offset = address - base
                return f"{area}{offset - offset % 2}", offset % 2
        return f"D{address}", None

    def read_holding_registers(self, address: int, count: int) -> list[int]:
        with self._lock:
            result = []
            for a in range(address, address + count):
                name, half = self._register(a)
                value = self.plc.get(name)
                result.append(value & 0xFFFF if half is None else _i32_to_u16_pair(value, self.swap_words)[half])
            return result

    def write_register(self, address: int, value: int) -> None:
        self.write_registers(address, [value])

    def write_registers(self, address: int, values) -> None:
        with self._lock:
            for i, value in enumerate(values):
                name, half = self._register(address + i)
                if half is None:
                    self.plc.mem[name] = value
                else:
                    pair = list(_i32_to_u16_pair(self.plc.get(name), self.swap_words))
                    pair[half] = value & 0xFFFF
                    self.plc.mem[name] = _u16_pair_to_i32(*pair, self.swap_words)
