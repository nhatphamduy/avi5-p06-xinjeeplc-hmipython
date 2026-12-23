"""Nguồn của chương trình PLC bản gọn. Chạy:  python _cu/build_gon.py  (GHI ĐÈ ../PLC1.xdp, mất các chỉnh sửa làm trong XDPPro)
Chỉ thay ladder và chú thích của ../PLC1.xdp, giữ nguyên tham số.

Cú pháp:  rung(điều_kiện, [lệnh...], (điều_kiện_thêm, [lệnh...]), ...)
  'X20' tiếp điểm thường mở (LD), '!X20' tiếp điểm thường đóng (LDI), 'P M3' sườn lên, 'F SM1000' sườn xuống, 'MEP'
  '= D100 K11' / '<> K0 D110' so sánh 16 bit, 'D= HD0 HSD0' / 'D<> ...' so sánh 32 bit
  OR(nhánh, nhánh, ...) mắc song song
"""
import io
import re
import zipfile
from pathlib import Path

HERE = Path(__file__).parent


def OR(*alts):
    return ("OR", [a if isinstance(a, list) else [a] for a in alts])


def S(n, *cond):  # bước n của chu trình chính
    return [f"= D100 K{n}", *cond]


def L(n, *cond):  # bước n của băng tải line 2
    return [f"= D200 K{n}", *cond]


def NEXT(n):
    return f"MOV K{n} D100"


def NEXT2(n):
    return f"MOV K{n} D200"


# Xi lanh (van 2 đầu) và băng tải
STOPPER_IN, STOPPER_OUT = ["SET Y10", "RST Y11"], ["SET Y11", "RST Y10"]
SHORT_IN, SHORT_OUT = ["SET Y12", "RST Y13"], ["SET Y13", "RST Y12"]
LONG_IN, LONG_OUT = ["SET Y14", "RST Y15"], ["SET Y15", "RST Y14"]
MAIN_FWD, MAIN_REV, MAIN_STOP = ["SET Y24", "RST Y25"], ["SET Y24", "SET Y25"], ["ZRST Y24 Y25"]
L2_FWD, L2_STOP = ["SET Y16", "RST Y17"], ["ZRST Y16 Y17"]
CLAMPED_OFF = ["X10", "X13", "X15"]  # stopper IN, kẹp ngắn OUT, kẹp dài OUT

PROGRAM = []


def rung(cond, outs=(), *branches):
    PROGRAM.append((list(cond), ([([], list(outs))] if outs else []) + [(list(c), list(o)) for c, o in branches]))


def title(text):
    PROGRAM.append(("#", text))


title("Khi PLC vào RUN: Manual, chưa về gốc. Tốc độ mặc định (vị trí phải tự teach)")
rung(["P SM400"], ["RST Y20", "SET is_Manual", "RST is_Homing", "RST is_Reset"],
     (["D= K0 HD26"], ["DMOV K100000 HD26"]), (["D= K0 HD28"], ["DMOV K300 HD28"]))
# M2 = đã teach đủ vị trí (HD20 = 0 là hợp lệ vì trùng gốc)
rung(["SM0"], ["RST M2"])
rung(["D<> K0 HD22", "D<> K0 HD24", "D<> K0 HD30", "D<> K0 HD32"], ["SET M2"])

title("Phát xung 2 trục: M3 = transfer tới HD0, M4 = camera tới HD10")
rung(["P M3"], ["DMOV HD26 HD2", "DMOV HD28 HD4"],
     (["X20", "!M20", "is_Homing", "!X24", "!X25"], ["DRVA HD0 HD2 HD4 Y0 Y4"]))
rung(["F SM1000"], ["RST M3"])
rung(["P M4"], ["DMOV K10000 HD12", "DMOV K300 HD14"],
     (["X20", "!M20", "is_Homing"], ["DRVA HD10 HD12 HD14 Y1 Y5"]))
rung(["F SM1020"], ["RST M4"])
rung(["M3", "D= HD0 HSD0", "!SM1000"], ["RST M3"])
rung(["M4", "D= HD10 HSD4", "!SM1020"], ["RST M4"])

title("Jog tay + watchdog HMI")
rung(["M65", "!M66"], ["TMR T20 K100 K10"])
rung(["M66"], ["RST M66"])
rung(["T20"], ["ZRST M13 M16", "RST M65", "RST M22"])
# Jog chỉ chạy khi HMI còn giữ M65 (watchdog), không EMG, không đang về gốc
rung(["X20", "!M20", "is_Manual", "!M1", "M65"], [],
     (["M13", "!M15"], ["PLSF K5000 K1 Y0"]), (["M15", "!M13"], ["PLSF K-1000 K1 Y0"]),
     (["M14", "!M16"], ["PLSF K1000 K1 Y1"]), (["M16", "!M14"], ["PLSF K-1000 K1 Y1"]))

MANUAL_CMDS = ["ZRST M60 M64", "ZRST M70 M74"]
# Đang Auto: xóa ngay lệnh jog / teaching / chạy tới điểm
rung(["!is_Manual"], ["ZRST M13 M16", *MANUAL_CMDS])

title("An toàn, Reset, Dừng khẩn, Về gốc, Start")
# M300 = bỏ qua cảm biến an toàn: CHỈ khi băng tải đang đẩy hàng ra (bước 45..47), tối đa 15s.
# Tính lại mỗi vòng quét nên thiết bị ngoài không ép được M300.
rung(["SM0"], ["RST M300"])
rung([OR("= D100 K45", "= D100 K46", "= D100 K47")], ["SET M300"])
rung(["M300"], ["TMR T10 K150 K100"])
rung(["T10"], ["SET M20"])
rung(["!X27", "!is_Manual", "!M300"], ["SET M20"])
rung(["!is_Manual", "!is_Homing"], ["SET M20"])
# Reset chỉ xóa lỗi ở SƯỜN LÊN và khi nút EMG đã nhả
rung([OR("P X22", "P M22"), "X20"], ["RST M20", "RST M11"])
# EMG thường đóng: mất tín hiệu X20 (nhấn nút hoặc đứt dây) thì chốt lỗi đến khi Reset
rung(["!X20"], ["SET M20"])
rung([OR("X22", "M22")], [],
     (["X20", "is_Manual"], ["ZRST D100 D110", "SET is_Reset"]),
     (["X20", "is_Manual", "is_Homing"], ["RST M22"]))
# Về gốc: phải GIỮ Reset liên tục 5s (nút tủ X22, hoặc M22 kèm watchdog M65 của HMI); nhả ra là đếm lại
rung([OR("X22", ["M22", "M65"]), "X20", "!M20", "is_Manual", "!is_Homing"], ["TMR T4 K500 K10"])
rung(["P T4"], [*STOPPER_IN, *SHORT_OUT, *LONG_OUT, "SET M1", "RST M22"])
rung([OR("!X20", "M20")], [
    "ZRST D100 D110", "ZRST D200 D210", "ZRST M0 M6", "ZRST M13 M16", *MANUAL_CMDS, *L2_STOP, *MAIN_STOP, "ZRST Y10 Y15", "RST Y6",
    "SET is_Manual", "RST is_Reset", "RST is_Homing", "RST Y20", "RST M22", "RST M27",
    "RST M201", "RST M300", "STOP Y0 K1", "STOP Y1 K1"])
# Chỉ về gốc khi 2 xi lanh kẹp đã mở
rung(["M1", "X20", "!M20", "is_Manual"], [],
     (["!X24", "!X25", "X13", "X15", "MEP"], ["ZRN K1 Y0", "ZRN K1 Y1"]),
     (["F SM1000"], ["SET M5"]), (["F SM1020"], ["SET M6"]),
     (["M5", "M6", "D= K0 HSD0", "D= K0 HSD4"], ["RST M1", "SET is_Homing", "ZRST M5 M6"]))
rung([OR("X21", "M21"), "X20", "is_Manual", "is_Homing", "is_Reset", "!M1", "M2"],
     ["RST is_Manual", NEXT(10), NEXT2(10), "RST M21"])

title("D100 = 1x: khởi tạo (đẩy hàng cũ ra)")
rung(S(10), [*STOPPER_IN, *SHORT_OUT, *LONG_OUT, NEXT(11)])
rung(S(11, *CLAMPED_OFF), [*MAIN_REV, NEXT(12)])
rung(S(12), [], ([], ["TMR T0 K500 K10"]), ([OR("T0", "X24")], [*MAIN_STOP, NEXT(20)]))

title("D100 = 2x: nhận hàng từ máy trước")
rung(S(20), [*STOPPER_OUT, "DMOV HD20 HD0"], (["D<> HD0 HSD0"], ["SET M3"]), ([], [NEXT(21)]))
rung(S(21, "X11", "D= HD0 HSD0", "!M3"), [NEXT(22)])
rung(S(22, "X3"), [], (["!X24"], ["SET Y20"]), (["X24"], [*MAIN_FWD, NEXT(23)]))
rung(S(23, "!X24", "X26"), ["RST Y20", "TMR T8 K200 K10"], (["P T8"], [*MAIN_STOP, NEXT(30)]))

title("D100 = 3x: chụp ảnh 2 điểm (M10 = đang ở điểm 1)")
rung(S(30), ["SET M10", NEXT(31)])
rung(S(31), [], (["M10"], ["DMOV HD30 HD10"]), (["!M10"], ["DMOV HD32 HD10"]))
rung(S(31), ["TMR T7 K10 K10"],
     (["D= HD10 HSD4", "!M4", "T7"], [*SHORT_IN, NEXT(32)]),
     (["D<> HD10 HSD4", "MEP"], ["SET M4"]))
rung(S(32, "X12"), [*LONG_IN, NEXT(33)])
rung(S(33), ["TMR T5 K500 K10"], (["P T5"], ["SET Y6", *LONG_OUT, NEXT(34)]))
rung(S(34, "X15"), ["SET M0", "MOV K0 D110", NEXT(35)])
rung(S(35, "<> K0 D110"), ["RST M0", "RST Y6"])
rung(S(35, "<> K0 D110", "<> K1 D110", "<> K2 D110", OR("!M10", "<> K3 D110")), ["SET M11", "SET M20"])
rung(S(35, "M10", "= K3 D110"), ["RST M10", NEXT(31)])
rung(S(35, OR("= K1 D110", "= K2 D110")), [*STOPPER_IN, *SHORT_OUT, *LONG_OUT, NEXT(36)])
rung(S(36, *CLAMPED_OFF), [NEXT(40)])

title("D100 = 4x: trả hàng (D110 = 1: line 1, D110 = 2: line 2)")
rung(S(40), [], (["= D110 K1"], ["DMOV HD22 HD0"]), (["= D110 K2"], ["DMOV HD24 HD0"]))
rung(S(40), ["TMR T6 K10 K10"],
     (["D= HD0 HSD0", "!M3", "T6"], [NEXT(44)]),
     (["MEP"], ["SET M3"]))
rung(S(44, OR(["= D110 K1", "X30"], ["= D110 K2", OR("M201", "M27")]), "X10"), [*STOPPER_IN, NEXT(45)])
rung(S(45, *CLAMPED_OFF), [*MAIN_FWD, NEXT(46)])
rung(S(46, "X25"), [NEXT(47)])
# Dừng băng tải khi hàng đã rời X25 VÀ cảm biến an toàn thông suốt liên tục 2s
rung(S(47, "!X25", "X27"), ["TMR T2 K20 K100"], (["P T2"], [*MAIN_STOP, NEXT(20)]))

title("D200: băng tải line 2 (M201 = đang chờ nhận hàng)")
rung(L(10), [*L2_FWD, NEXT2(11)])
rung(L(11), ["TMR T9 K300 K10"], ([OR("T9", "X17")], [*L2_STOP, NEXT2(12)]))
rung(L(12, "X17"), [NEXT2(30)])
rung(L(12, "!X17"), ["SET M201", NEXT2(20)])
rung(L(20, "X16"), [*L2_FWD, NEXT2(21)])
rung(L(21, "X16"), [NEXT2(22)])
rung(L(22, "!X16"), [*L2_STOP, "RST M201", NEXT2(10)])
rung(L(30, "!X16", "!X17"), ["SET M201", NEXT2(20)])

title("Teaching (M60..M64) và chạy tới điểm (M70..M74)")
rung(["X20", "!M20", "is_Manual", "is_Homing", "!M1"], [],
     *[([f"M{m}"], [f"DMOV {src} {hd}"]) for m, src, hd in (
         (60, "HSD0", "HD20"), (61, "HSD0", "HD22"), (62, "HSD0", "HD24"),
         (63, "HSD4", "HD30"), (64, "HSD4", "HD32"))],
     *[([f"M{m}", "X13", "X15"], [f"DMOV {hd} HD0", "SET M3"]) for m, hd in (
         (70, "HD20"), (71, "HD22"), (72, "HD24"))],
     *[([f"M{m}"], [f"DMOV {hd} HD10", "SET M4"]) for m, hd in ((73, "HD30"), (74, "HD32"))])
# Lệnh không thực hiện được thì bỏ, không để treo rồi tự chạy sau
rung(["SM0"], MANUAL_CMDS)

title("Trạng thái cho HMI (M31 = đã về gốc)")
rung(["SM0"], ["RST M31"])
rung(["is_Homing"], ["SET M31"])

COMMENTS = """M0:trigger camera chup anh
M1:ve home
M2:da teach du vi tri
M3:run axis transfer
M4:run axis camera
M10:dang chup o diem 1
M11:loi vision
M13:jog transfer +
M14:jog camera +
M15:jog transfer -
M16:jog camera -
M20:emg mem
M21:start
M22:reset
M27:test line 2
M31:da ve goc (cho HMI)
M65:HMI dang jog
M66:HMI heartbeat jog
M201:line 2 dang cho nhan hang
M300:dang bo qua cam bien an toan (buoc 45-47)
D100:buoc chu trinh chinh (1x init 2x nhan 3x chup 4x tra)
D110:ket qua vision
D200:buoc bang tai line 2
HD0:toa do truc transfer
HD10:toa do truc camera
HD20:transfer vi tri 1 nhan hang
HD22:transfer vi tri 2 tra line 1
HD24:transfer vi tri 3 tra line 2
HD26:toc do auto transfer Hz
HD28:tang giam toc transfer ms
HD30:camera diem 1
HD32:camera diem 2
X3:vi tri line 1
X20:emg
X21:start
X22:reset
X24:cb dau bang tai
X25:cb cuoi bang tai
X26:cb giua bang tai
X27:cam bien an toan
Y20:lien dong may truoc"""


# --------------------------------------------------------------------------- sinh ladder
class Grid:
    def __init__(self):
        self.contacts = {}  # (row, col) -> [flags, type, text]
        self.outs = {}      # row -> [flags, type, text]
        self.hline = set()
        self.vflag = {}
        self.mep = 0

    def vertical(self, col, r0, r1):
        if col == 0:
            return
        for r in range(r0, r1):
            self.vflag[(r, col)] = self.vflag.get((r, col), 0) | 2
            self.vflag[(r + 1, col)] = self.vflag.get((r + 1, col), 0) | 1

    def contact(self, row, col, item, first):
        words = item.split()
        wide = 1
        if item == "MEP":
            ty, text = 83, f"ANDMEP;{self.mep}"
            self.mep += 1
        elif words[0] in ("P", "F"):
            ty = 30 if words[0] == "P" else 31
            text = f"{'LD' if first else 'AND'}{words[0]} {words[1]}"
        elif words[0] in ("=", "<>", "D=", "D<>"):
            d, op = ("D", words[0][1:]) if words[0][0] == "D" else ("", words[0])
            ty = {("", "="): 4, ("", "<>"): 8, ("D", "="): 33, ("D", "<>"): 37}[(d, op)]
            text = f"{d}{'LD' if first else 'AND'}{op} {words[1]} {words[2]}"
            wide = 2
        else:
            neg = item.startswith("!")
            ty = 3 if neg else 2
            text = f"{('LDI' if first else 'ANI') if neg else ('LD' if first else 'AND')} {item.lstrip('!')}"
        for i in range(wide):
            self.contacts[(row, col + i)] = [0, ty + i if ty in (4, 8, 33, 37) else ty, text]
        return col + wide

    def series(self, items, row, col, first=True):
        """Đặt các phần tử nối tiếp; trả về (cột kết thúc, số hàng chiếm)."""
        height = 1
        for item in items:
            if isinstance(item, tuple):
                r, ends, starts = row, [], []
                for alt in item[1]:
                    starts.append(r)
                    end, h = self.series(alt, r, col)
                    ends.append((r, end))
                    r += h
                width = max(e for _, e in ends)
                for r_alt, end in ends:
                    self.hline.update((r_alt, c) for c in range(end, width))
                self.vertical(col, starts[0], starts[-1])
                self.vertical(width, starts[0], starts[-1])
                col, height = width, max(height, r - row)
            else:
                col = self.contact(row, col, item, first)
            first = False
        assert col <= 11, f"rung quá dài: {items}"
        return col, height

    def rung(self, row, cond, branches):
        col, height = self.series(cond, row, 0)
        r, starts = row, []
        for extra, outs in branches:
            starts.append(r)
            end, h = self.series(extra, r, col, first=False)
            self.hline.update((r, c) for c in range(end, 11))
            for i, out in enumerate(outs):
                flags = (1 if i else 0) | (2 if i < len(outs) - 1 else 0)
                op = out.split()[0]
                self.outs[r + i] = [flags, {"SET": 23, "RST": 24}.get(op, 21), out]
            r += max(h, len(outs))
        self.vertical(col, starts[0], starts[-1])
        return max(r, row + height)

    def dump(self):
        rows = sorted({k[0] for k in self.contacts} | set(self.outs) | {k[0] for k in self.hline | set(self.vflag)})
        lines, nodes = [], []
        for r in rows:
            cells = []
            for c in range(11):
                if (r, c) not in self.contacts:
                    v = self.vflag.get((r, c), 0) + (10 if (r, c) in self.hline else 0)
                    if v:
                        cells.append(f"{c},{v}")
            if cells:
                lines.append(f"{r}:" + ",".join(cells) + ",")
            out = []
            for c in range(11):
                if (r, c) in self.contacts:
                    f, ty, text = self.contacts[(r, c)]
                    out.append(f"{c},{f | self.vflag.get((r, c), 0)},{ty},{text}")
            if r in self.outs:
                f, ty, text = self.outs[r]
                out.append(f"11,{f},{ty},{text}")
            if out:
                nodes.append(f"{r}:" + ",".join(out) + ",")
        esc = lambda s: s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;").replace(" ", "\t")
        return "\r\n".join(lines), "\r\n".join(esc(n) for n in nodes), len(rows)


def build(src=HERE.parent / "PLC1.xdp", dst=HERE.parent / "PLC1.xdp"):
    grid, row = Grid(), 0
    for cond, body in PROGRAM:
        if cond != "#":
            row = grid.rung(row, cond, body)
    lines, nodes, n_rows = grid.dump()

    def patch(xml):
        for tag, body in (("CompressLines", lines), ("CompressLadNodes", nodes)):
            xml, n = re.subn(rf"(<{tag}>).*?(</{tag}>)", lambda m: m[1] + body + m[2], xml, flags=re.S)
            assert n == 1, tag
        return re.sub(r"<LadNodesInstExInfoArr>.*?</LadNodesInstExInfoArr>", "<LadNodesInstExInfoArr />", xml, flags=re.S)

    source = io.BytesIO(Path(src).read_bytes())  # đọc hết trước: src và dst có thể là cùng một file
    with zipfile.ZipFile(source) as zin, zipfile.ZipFile(dst, "w") as zout:
        for info in zin.infolist():
            name = info.orig_filename.replace("/", "\\")
            data = zin.read(info)
            if name.endswith(("ladnodes_instlist.xmd", "ladmodules.xmd")):
                data = patch(data.decode("utf-8")).encode("utf-8")
            elif name.endswith("regcomment.xmd"):
                text = "\r\n".join(COMMENTS.splitlines()) + "\r\n"
                data = re.sub(r"(<CompressRegComments>).*?(</CompressRegComments>)", lambda m: m[1] + text + m[2],
                              data.decode("utf-8"), flags=re.S).encode("utf-8")
            out = zipfile.ZipInfo(info.filename, info.date_time)
            out.filename = name  # XDPPro dùng dấu \
            out.compress_type, out.create_system = zipfile.ZIP_DEFLATED, 0
            zout.writestr(out, data)
    return n_rows


if __name__ == "__main__":
    print(f"PLC1.xdp: {sum(c != '#' for c, _ in PROGRAM)} rung, {build()} hàng")
