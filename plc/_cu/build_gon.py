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


title("Khi PLC vào RUN: Manual, chưa về gốc. Tốc độ mặc định, vị trí nhận hàng 10 xung (vị trí khác phải teach)")
rung(["P SM400"], ["RST Y20", "SET is_Manual", "RST is_Homing", "RST is_Reset"],
     (["D= K0 HD20"], ["DMOV K10 HD20"]), (["D= K0 HD26"], ["DMOV K100000 HD26"]), (["D= K0 HD28"], ["DMOV K300 HD28"]),
     (["D= K0 HD34"], ["DMOV K10000 HD34"]), (["D= K0 HD36"], ["DMOV K300 HD36"]),
     (["= K0 HD38"], ["MOV K10 HD38"]), (["= K0 HD40"], ["MOV K10 HD40"]), (["= K0 HD42"], ["MOV K50 HD42"]))
# M2 = đã teach đủ vị trí (HD20 = 0 là hợp lệ vì trùng gốc)
rung(["SM0"], ["RST M2"])
rung(["D<> K0 HD22", "D<> K0 HD24", "D<> K0 HD30", "D<> K0 HD32"], ["SET M2"])

title("Phát xung 2 trục: M3 = transfer tới HD0, M4 = camera tới HD10")
rung(["P M3"], ["DMOV HD26 HD2", "DMOV HD28 HD4"],
     (["X20", "!M20", "is_Homing", "!X24", "!X25"], ["DRVA HD0 HD2 HD4 Y0 Y4"]))
rung(["F SM1000"], ["RST M3"])
rung(["P M4"], ["DMOV HD34 HD12", "DMOV HD36 HD14"],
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

title("D100 = 2x: nhận hàng từ máy trước, định vị 2 lần (M7 = đang ở lần 2)")
# 3 xi lanh đều OUT để đón hàng: chặn phi ra, 2 kẹp mở
rung(S(20), [*STOPPER_OUT, *SHORT_OUT, *LONG_OUT, "RST M7", "DMOV HD20 HD0"],
     (["D<> HD0 HSD0"], ["SET M3"]), ([], [NEXT(21)]))
rung(S(21, "X11", "X13", "X15", "D= HD0 HSD0", "!M3"), [NEXT(22)])
# Tạm bỏ qua X3 (cb vị trí nhận hàng, dùng để phát hiện trượt xung)
rung(S(22), [], (["!X24"], ["SET Y20"]), (["X24"], [*MAIN_FWD, NEXT(23)]))
rung(S(23, "!X24", "X26"), ["RST Y20", "TMR T8 HD38 K100"], (["P T8"], [*MAIN_STOP, NEXT(24)]))
# Định vị: kẹp ngắn vào -> kẹp dài vào HD42 (mặc định 5s, không hết hành trình nên không chờ X14) -> nhả kẹp dài
rung(S(24), [*SHORT_IN, NEXT(25)])
rung(S(25, "X12"), [*LONG_IN, NEXT(26)])
rung(S(26), ["TMR T5 HD42 K100"], (["P T5"], [*LONG_OUT, NEXT(27)]))
# Lần 1: nhả kẹp ngắn, băng tải quay thêm HD40 rồi định vị lại. Lần 2: giữ kẹp ngắn, đi chụp ảnh
rung(S(27, "X15"), [], (["!M7"], [*SHORT_OUT, NEXT(28)]), (["M7"], [NEXT(30)]))
rung(S(28, "X13"), [*MAIN_FWD, NEXT(29)])
rung(S(29), ["TMR T11 HD40 K100"], (["P T11"], [*MAIN_STOP, "SET M7", NEXT(24)]))

title("D100 = 3x: chụp ảnh 2 điểm (M10 = đang ở điểm 1)")
rung(S(30), ["SET M10", NEXT(31)])
rung(S(31), [], (["M10"], ["DMOV HD30 HD10"]), (["!M10"], ["DMOV HD32 HD10"]))
rung(S(31), ["TMR T7 K10 K10"],
     (["D= HD10 HSD4", "!M4", "T7"], ["SET Y6", NEXT(32)]),
     (["D<> HD10 HSD4", "MEP"], ["SET M4"]))
# Đèn camera sáng ổn định 0.5s rồi mới trigger
rung(S(32), ["TMR T12 K50 K10"], (["P T12"], ["SET M0", "MOV K0 D110", NEXT(35)]))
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

# Trạng thái xi lanh theo code PLC gốc (D0..D5): IN = thu vào, OUT = đẩy ra. Ưu tiên code gốc hơn bảng IO Excel.
COMMENTS = """X0:cb gốc trục transfer
X1:giới hạn + trục transfer
X2:giới hạn - trục transfer
X3:cb vị trí nhận hàng (tạm không dùng)
X4:cb transfer vị trí 2
X5:cb gốc trục camera
X6:giới hạn + trục camera
X7:giới hạn - trục camera
X10:cb xi lanh chặn IN (đã thu, cho hàng qua)
X11:cb xi lanh chặn OUT (đã phi ra, đang chặn)
X12:cb xi lanh kẹp ngắn IN (đang kẹp)
X13:cb xi lanh kẹp ngắn OUT (đã nhả)
X14:cb xi lanh kẹp dài IN (không dùng vì kẹp dài không hết hành trình)
X15:cb xi lanh kẹp dài OUT (đã nhả)
X16:cb đầu vào băng tải line 2
X17:cb đầu ra băng tải line 2
X20:nút dừng khẩn EMG (thường đóng, ON = bình thường)
X21:nút Start
X22:nút Reset (giữ 5s để về gốc)
X24:cb đầu băng tải chính (vào)
X25:cb cuối băng tải chính (ra)
X26:cb giữa băng tải chính
X27:cảm biến an toàn đầu ra (ON = thông, OFF = bị che)
X30:máy sau line 1 yêu cầu hàng
Y0:xung trục transfer
Y1:xung trục camera
Y4:chiều trục transfer
Y5:chiều trục camera
Y6:đèn camera
Y10:xi lanh chặn IN (thu vào, cho hàng qua)
Y11:xi lanh chặn OUT (phi ra chặn hàng)
Y12:xi lanh kẹp ngắn IN (kẹp)
Y13:xi lanh kẹp ngắn OUT (nhả)
Y14:xi lanh kẹp dài IN (kẹp)
Y15:xi lanh kẹp dài OUT (nhả)
Y16:băng tải line 2 chạy
Y17:băng tải line 2 đảo chiều
Y20:liên động máy trước (gọi hàng)
Y24:băng tải chính chạy
Y25:băng tải chính đảo chiều (ON cùng Y24 = chạy nghịch)
M0:trigger camera chụp ảnh
M1:đang về gốc
M2:đã teach đủ vị trí
M3:lệnh chạy trục transfer
M4:lệnh chạy trục camera
M5:trục transfer đã về gốc xong
M6:trục camera đã về gốc xong
M7:đang định vị lần 2
M10:đang chụp ở điểm 1
M11:lỗi vision
M13:jog trục transfer +
M14:jog trục camera +
M15:jog trục transfer -
M16:jog trục camera -
M20:lỗi dừng máy (EMG, cảm biến an toàn, lỗi)
M21:Start từ HMI
M22:Reset từ HMI (giữ 5s để về gốc)
M27:test giả lập line 2 yêu cầu hàng
M31:đã về gốc (cho HMI)
M60:teach transfer vị trí 1 (nhận hàng)
M61:teach transfer vị trí 2 (trả line 1)
M62:teach transfer vị trí 3 (trả line 2)
M63:teach camera điểm 1
M64:teach camera điểm 2
M65:HMI đang giữ nút jog hoặc Reset
M66:nhịp heartbeat của HMI
M70:chạy tới transfer vị trí 1
M71:chạy tới transfer vị trí 2
M72:chạy tới transfer vị trí 3
M73:chạy tới camera điểm 1
M74:chạy tới camera điểm 2
M201:băng tải line 2 đang chờ nhận hàng
M300:đang bỏ qua cảm biến an toàn (chỉ bước 45-47)
D100:bước chu trình chính (1x khởi tạo, 2x nhận và định vị, 3x chụp, 4x trả)
D110:kết quả vision (1 = line 1, 2 = line 2, 3 = chụp lại)
D200:bước băng tải line 2
D210:cuối vùng thanh ghi line 2 (xóa khi dừng)
HD0:tọa độ đích trục transfer
HD2:tốc độ phát xung trục transfer
HD4:thời gian tăng giảm tốc trục transfer
HD10:tọa độ đích trục camera
HD12:tốc độ phát xung trục camera
HD14:thời gian tăng giảm tốc trục camera
HD20:transfer vị trí nhận hàng (mặc định 10 xung)
HD22:transfer vị trí 2 trả line 1
HD24:transfer vị trí 3 trả line 2
HD26:tốc độ auto trục transfer (Hz)
HD28:tăng giảm tốc trục transfer (ms)
HD30:camera điểm 1
HD32:camera điểm 2
HD34:tốc độ cài đặt trục camera (Hz)
HD36:tăng giảm tốc cài đặt trục camera (ms)
HD38:băng quay thêm sau X26, đơn vị 0.1s (mặc định 1s)
HD40:băng quay thêm lần 2, đơn vị 0.1s (mặc định 1s)
HD42:thời gian kẹp dài, đơn vị 0.1s (mặc định 5s)
HSD0:vị trí hiện tại trục transfer
HSD4:vị trí hiện tại trục camera
SM0:luôn ON khi PLC chạy
SM400:ON 1 vòng quét đầu khi PLC RUN
SM1000:trục Y0 đang phát xung
SM1020:trục Y1 đang phát xung
T0:thời gian đẩy hàng cũ khi khởi tạo (5s)
T2:trễ dừng băng tải sau khi hàng ra (2s)
T4:giữ Reset 5s để về gốc
T5:thời gian kẹp dài khi định vị (HD42)
T6:trễ ổn định trục transfer
T7:trễ ổn định trục camera
T8:băng quay thêm sau X26 (HD38)
T9:thời gian chờ băng tải line 2 (30s)
T10:giới hạn bỏ qua cảm biến an toàn (15s)
T11:băng quay thêm trước định vị lần 2 (HD40)
T12:đèn camera sáng ổn định (0.5s)
T20:watchdog HMI (1s)"""

# Chú thích biến toàn cục
VAR_COMMENTS = {
    "is_Manual": "ON = chế độ Manual, OFF = đang Auto",
    "is_Homing": "ON = đã về gốc",
    "is_Reset": "ON = đã nhấn Reset (điều kiện Start)",
    "line2_yc_sp": "không còn dùng trong chương trình",
}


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
            elif name.endswith("globalvartablelist.xmd"):
                xml = data.decode("utf-8")
                for var, note in VAR_COMMENTS.items():
                    xml, n = re.subn(rf"(<VarName>{var}</VarName>(?:(?!</BaseInfo>).)*?)(?:<VarComment />|<VarComment>[^<]*</VarComment>)",
                                     lambda m: f"{m[1]}<VarComment>{note}</VarComment>", xml, flags=re.S)
                    assert n == 1, var
                data = xml.encode("utf-8")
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
