"""Bản đồ IO & thanh ghi cho PLC Xinje XD5E-60 (Dự án [Foxconn P05] AVI5_CaiTien).

Nguồn đối chiếu:
- plc/PLC1.xdp (regcomment.xmd, ladnodes_instlist.xmd, plcinfo.xmd, prjinfo.xmd)
- avi5 cải tiến.xlsx (Sheet1)
"""

from dataclasses import dataclass

# ---------------------------------------------------------------------------
# Thông số kết nối mặc định (lấy từ prjinfo.xmd & plcinfo.xmd)
# ---------------------------------------------------------------------------
PLC_MODEL = "XD5E-60"
DEFAULT_PLC_IP = "192.168.6.6"  # XNet_fix_addr trong prjinfo.xmd
DEFAULT_MODBUS_PORT = 502       # Modbus TCP port chuẩn
DEFAULT_UNIT_ID = 1             # StationNum = 1 trong plcinfo.xmd

# Serial mặc định (khi dùng Modbus RTU qua RS232/RS485)
DEFAULT_BAUDRATE = 19200
DEFAULT_PARITY = "E"
DEFAULT_STOPBITS = 1

# ---------------------------------------------------------------------------
# Địa chỉ cơ sở Modbus cho PLC Xinje XD / XD5E
# ---------------------------------------------------------------------------
MODBUS_BASE_M = 0x0000     # Coil (FC01/05/15) - đánh số thập phân
MODBUS_BASE_X = 0x5000     # Discrete Input (FC02) - đánh số bát phân (octal)
MODBUS_BASE_Y = 0x6000     # Coil (FC01/05/15) - đánh số bát phân (octal)
MODBUS_BASE_D = 0x0000     # Holding Register (FC03/06/16) - thập phân
MODBUS_BASE_HD = 0xA080    # Holding Register (FC03/06/16) - thập phân (retentive)
MODBUS_BASE_HSD = 0xB880   # Holding Register (FC03/06/16) - thập phân (high-speed)


# ---------------------------------------------------------------------------
# Bit điều khiển nội (M) - dùng trực tiếp trong chương trình Python
# ---------------------------------------------------------------------------
# Jog 2 trục
M_JOG_TRANSFER_POS = 13    # M13: Jog trục 0 (Transfer) +   [PLSF K5000 K1 Y0]
M_JOG_TRANSFER_NEG = 15    # M15: Jog trục 0 (Transfer) -   [PLSF K-1000 K1 Y0]
M_JOG_CAMERA_POS = 14      # M14: Jog trục 1 (Camera) +     [PLSF K1000 K1 Y1]
M_JOG_CAMERA_NEG = 16      # M16: Jog trục 1 (Camera) -     [PLSF K-1000 K1 Y1]

# Watchdog jog: HMI bật M65 khi jog và ghi M66 liên tục; mất M66 quá 1s (T20) PLC tắt M13..M16
M_JOG_WATCH = 65
M_JOG_HEARTBEAT = 66
JOG_HEARTBEAT_S = 0.2

# Nút điều khiển chính
# LƯU Ý: Trong PLC1.xdp:
#   - M20 = EMG (dừng khẩn cấp, giữ ON cho tới khi Reset M22/X22)
#   - M21 = START (start test - PLC tự RST M21 sau khi kích M100, M200)
#   - M22 = RESET (reset test - xóa M20, ZRST D100..D110, đợi T4=5s kích ZRN về home rồi PLC tự RST M22)
M_EMG = 20
M_START = 21
M_RESET = 22

# Bit chức năng khác (PLC1.xdp)
M_TRIGGER_VISION = 0       # M0: Trigger camera chụp ảnh
M_HOME = 1                 # M1: Về home (ZRN Y0 & Y1)
M_TAUGHT = 2               # M2: Đã teach đủ vị trí (điều kiện Start)
M_HOMED = 31               # M31: Đã về gốc
M_RUN_TRANSFER = 3         # M3: Chạy trục Transfer đến tọa độ HD0
M_RUN_CAMERA = 4           # M4: Chạy trục Camera đến tọa độ HD10
M_CHECK_VISION_2 = 10      # M10: ON = đang chụp ở điểm 1, OFF = điểm 2
M_VISION_ERR = 11          # M11: Cờ lỗi Vision
M_TEST = 27                # M27: Test line 2
M_L2_READY = 201           # M201: Băng line 2 đang chờ nhận hàng
M_BYPASS_SAFETY = 300      # M300: Bỏ qua cảm biến an toàn

# Bit Teaching & chạy thử tới điểm
M_TEACH_T1 = 60            # M60: Teach Transfer vị trí 1 (Nhận hàng -> HD20)
M_TEACH_T2 = 61            # M61: Teach Transfer vị trí 2 (Trả line 1, D110=1 -> HD22)
M_TEACH_T3 = 62            # M62: Teach Transfer vị trí 3 (Trả line 2, D110=2 -> HD24)
M_TEACH_C1 = 63            # M63: Teach Camera vị trí 1 (-> HD30)
M_TEACH_C2 = 64            # M64: Teach Camera vị trí 2 (-> HD32)

M_GOTO_T1 = 70             # M70: Chạy Manual Transfer tới HD20
M_GOTO_T2 = 71             # M71: Chạy Manual Transfer tới HD22
M_GOTO_T3 = 72             # M72: Chạy Manual Transfer tới HD24
M_GOTO_C1 = 73             # M73: Chạy Manual Camera tới HD30
M_GOTO_C2 = 74             # M74: Chạy Manual Camera tới HD32

# ---------------------------------------------------------------------------
# Thanh ghi D (16-bit) & HD / HSD (32-bit signed, low-word trước)
# ---------------------------------------------------------------------------
D_STEP_MAIN = 100          # D100: Bước chu trình chính (0 = Manual/dừng)
D_VISION_RESULT = 110      # D110: Kết quả vision (1: line 1, 2: line 2, 3: chụp lại)
D_STEP_LINE2 = 200         # D200: Bước băng tải line 2

STEP_GROUPS = {1: "Khởi tạo", 2: "Nhận hàng", 3: "Chụp ảnh", 4: "Trả hàng"}

# HD (32-bit)
HD_TRANSFER_POS = 0        # HD0-HD1: Tọa độ đặt trục Transfer
HD_TRANSFER_SPEED = 2      # HD2-HD3: Tốc độ phát xung trục Transfer (Hz)
HD_TRANSFER_ACC = 4        # HD4-HD5: Thời gian tăng giảm tốc trục Transfer (ms)
HD_CAMERA_POS = 10         # HD10-HD11: Tọa độ đặt trục Camera
HD_CAMERA_SPEED = 12       # HD12-HD13: Tốc độ phát xung trục Camera (Hz)
HD_CAMERA_ACC = 14         # HD14-HD15: Thời gian tăng giảm tốc trục Camera (ms)

# Vùng nhớ Teaching lưu giữ khi mất điện (PLC1.xdp)
HD_TEACH_T1 = 20           # HD20-HD21: Transfer vị trí 1 (nhận hàng từ máy trước)
HD_TEACH_T2 = 22           # HD22-HD23: Transfer vị trí 2 (trả hàng line 1, D110=1)
HD_TEACH_T3 = 24           # HD24-HD25: Transfer vị trí 3 (trả hàng line 2, D110=2)
HD_TRANSFER_AUTO_SPEED = 26  # HD26-HD27: Tốc độ Auto trục Transfer (Hz, mặc định 100000)
HD_TRANSFER_AUTO_ACC = 28    # HD28-HD29: Thời gian tăng/giảm tốc Auto Transfer (ms, mặc định 300)
HD_TEACH_C1 = 30           # HD30-HD31: Camera vị trí chụp 1 (lần 1)
HD_CAMERA_AUTO_SPEED = 34  # HD34-HD35: Tốc độ trục Camera (Hz, mặc định 10000)
HD_CAMERA_AUTO_ACC = 36    # HD36-HD37: Tăng/giảm tốc trục Camera (ms, mặc định 300)
# Thời gian (16 bit, đơn vị 0.1s)
HD_TIME_AFTER_X26 = 38     # băng quay thêm sau X26
HD_TIME_SECOND_PASS = 40   # băng quay thêm trước định vị lần 2
HD_TIME_LONG_CLAMP = 42    # thời gian kẹp dài
HD_TEACH_C2 = 32           # HD32-HD33: Camera vị trí chụp 2 (lần 2 khi D110=3)

TEACH_POINTS: dict[str, tuple[str, int, int, int]] = {
    # key: (label, hd_reg, m_teach, m_goto)
    "t1": ("Transfer Vị trí 1 — Nhận hàng", HD_TEACH_T1, M_TEACH_T1, M_GOTO_T1),
    "t2": ("Transfer Vị trí 2 — Trả Line 1 (D110=1)", HD_TEACH_T2, M_TEACH_T2, M_GOTO_T2),
    "t3": ("Transfer Vị trí 3 — Trả Line 2 (D110=2)", HD_TEACH_T3, M_TEACH_T3, M_GOTO_T3),
    "c1": ("Camera Vị trí 1 — Chụp lần 1", HD_TEACH_C1, M_TEACH_C1, M_GOTO_C1),
    "c2": ("Camera Vị trí 2 — Chụp lại (D110=3)", HD_TEACH_C2, M_TEACH_C2, M_GOTO_C2),
}

# HSD (32-bit position counter - đọc vị trí hiện tại)
HSD_TRANSFER_POS = 0       # HSD0-HSD1: Vị trí xung hiện tại trục Y0 (Transfer)
HSD_CAMERA_POS = 4         # HSD4-HSD5: Vị trí xung hiện tại trục Y1 (Camera)


# ---------------------------------------------------------------------------
# Bảng mô tả IO (đánh số bát phân chuẩn Xinje)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class IOPoint:
    name: str
    desc: str
    note: str = ""


INPUT_MAP: dict[str, IOPoint] = {
    "X0": IOPoint("X0", "Transfer Home"),
    "X1": IOPoint("X1", "Transfer Limit+"),
    "X2": IOPoint("X2", "Transfer Limit-"),
    "X3": IOPoint("X3", "Transfer vị trí 1 (line 1)"),
    "X4": IOPoint("X4", "Transfer vị trí 2"),
    "X5": IOPoint("X5", "Camera Home"),
    "X6": IOPoint("X6", "Camera Limit+"),
    "X7": IOPoint("X7", "Camera Limit-"),
    "X10": IOPoint("X10", "CB xi lanh chặn IN (stopper)"),
    "X11": IOPoint("X11", "CB xi lanh chặn OUT (stopper)"),
    "X12": IOPoint("X12", "CB xi lanh kẹp ngắn IN"),
    "X13": IOPoint("X13", "CB xi lanh kẹp ngắn OUT"),
    "X14": IOPoint("X14", "CB xi lanh kẹp dài IN"),
    "X15": IOPoint("X15", "CB xi lanh kẹp dài OUT"),
    "X16": IOPoint("X16", "CB đầu vào băng tải phụ (L2)"),
    "X17": IOPoint("X17", "CB đầu ra băng tải phụ (L2)"),
    "X20": IOPoint("X20", "Nút EMG cứng (NC: ON = bình thường)"),
    "X21": IOPoint("X21", "Nút Start cứng"),
    "X22": IOPoint("X22", "Nút Reset cứng"),
    "X24": IOPoint("X24", "CB đầu vào băng tải chính"),
    "X25": IOPoint("X25", "CB đầu ra băng tải chính"),
    "X26": IOPoint("X26", "CB giữa băng tải (PLC)", "Excel: Máy sau L1 yêu cầu hàng"),
    "X27": IOPoint("X27", "CB an toàn (PLC)", "Excel: Máy sau L2 yêu cầu hàng"),
    "X30": IOPoint("X30", "Máy sau line 1 yêu cầu hàng"),
}

OUTPUT_MAP: dict[str, IOPoint] = {
    "Y0": IOPoint("Y0", "Xung trục Transfer"),
    "Y1": IOPoint("Y1", "Xung trục Camera"),
    "Y4": IOPoint("Y4", "Chiều trục Transfer"),
    "Y5": IOPoint("Y5", "Chiều trục Camera"),
    "Y6": IOPoint("Y6", "Đèn Camera"),
    "Y10": IOPoint("Y10", "Xi lanh chặn IN"),
    "Y11": IOPoint("Y11", "Xi lanh chặn OUT"),
    "Y12": IOPoint("Y12", "Xi lanh kẹp ngắn IN"),
    "Y13": IOPoint("Y13", "Xi lanh kẹp ngắn OUT"),
    "Y14": IOPoint("Y14", "Xi lanh kẹp dài IN"),
    "Y15": IOPoint("Y15", "Xi lanh kẹp dài OUT"),
    "Y16": IOPoint("Y16", "Chạy băng tải phụ (L2)"),
    "Y17": IOPoint("Y17", "Chiều băng tải phụ (L2)"),
    "Y20": IOPoint("Y20", "Trigger liên động máy trước"),
    "Y24": IOPoint("Y24", "Chạy băng tải chính"),
    "Y25": IOPoint("Y25", "Chiều băng tải chính"),
}


# ---------------------------------------------------------------------------
# Hàm quy đổi địa chỉ Modbus
# ---------------------------------------------------------------------------
def parse_octal_io(label_or_octal: str) -> int:
    """Chuyển chuỗi IO bát phân (VD 'X20', 'Y10', '24') thành offset thập phân."""
    s = label_or_octal.strip().upper()
    if s.startswith(("X", "Y")):
        s = s[1:]
    return int(s, 8)


def m_addr(index: int) -> int:
    return MODBUS_BASE_M + index


def x_addr(io: str) -> int:
    return MODBUS_BASE_X + parse_octal_io(io)


def y_addr(io: str) -> int:
    return MODBUS_BASE_Y + parse_octal_io(io)


def d_addr(index: int) -> int:
    return MODBUS_BASE_D + index


def hd_addr(index: int) -> int:
    return MODBUS_BASE_HD + index


def hsd_addr(index: int) -> int:
    return MODBUS_BASE_HSD + index
