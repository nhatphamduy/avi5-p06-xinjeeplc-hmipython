"""Lớp điều khiển cấp cao cho máy AVI5 (PLC Xinje XD5E-60).

Đảm bảo an toàn:
- Khóa chéo (mutual exclusion) giữa Jog+ và Jog- trên mỗi trục.
- Hàm `stop_all_jog()` ghi đồng thời M13..M16 = OFF bằng 1 frame FC15 duy nhất.
- Dừng Jog tự động khi gọi EMG hoặc ngắt kết nối.
- Kiểm tra cảnh báo X20 (EMG cứng) và M20 (EMG mềm) trước khi cho Jog.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field

from plc_map import (
    HD_CAMERA_AUTO_ACC,
    HD_CAMERA_AUTO_SPEED,
    M_HOMED,
    M_TAUGHT,
    M_BYPASS_SAFETY,
    D_STEP_LINE2,
    D_STEP_MAIN,
    D_VISION_RESULT,
    HD_TEACH_C1,
    HD_TEACH_C2,
    HD_TEACH_T1,
    HD_TEACH_T2,
    HD_TEACH_T3,
    HD_TIME_AFTER_X26,
    HD_TIME_LONG_CLAMP,
    HD_TIME_SECOND_PASS,
    HD_TRANSFER_AUTO_ACC,
    HD_TRANSFER_AUTO_SPEED,
    HSD_CAMERA_POS,
    HSD_TRANSFER_POS,
    INPUT_MAP,
    M_CHECK_VISION_2,
    M_EMG,
    M_HOME,
    M_JOG_WATCH,
    M_JOG_CAMERA_NEG,
    M_JOG_CAMERA_POS,
    M_JOG_TRANSFER_NEG,
    M_JOG_TRANSFER_POS,
    M_L2_READY,
    M_RESET,
    M_START,
    M_TRIGGER_VISION,
    M_VISION_ERR,
    OUTPUT_MAP,
    TEACH_POINTS,
    parse_octal_io,
)
from xinje_modbus import BaseXinjeClient, hd_addr


@dataclass
class MachineStatus:
    """Ảnh chụp trạng thái máy trong 1 chu kỳ đọc."""

    # Vị trí xung 2 trục (HSD0, HSD4)
    transfer_pos: int = 0
    camera_pos: int = 0

    # Trạng thái bit Jog
    jog_transfer_pos: bool = False  # M13
    jog_transfer_neg: bool = False  # M15
    jog_camera_pos: bool = False    # M14
    jog_camera_neg: bool = False    # M16

    # Nút điều khiển chính
    emg_m20: bool = False           # M20
    start_m21: bool = False         # M21
    reset_m22: bool = False         # M22
    homing_m1: bool = False         # M1
    homed: bool = False             # M31
    taught: bool = False            # M2
    vision_trigger_m0: bool = False # M0
    vision_attempt1_m10: bool = False  # M10: ON = lần 1 (điểm 1), OFF = lần 2 (điểm 2)
    vision_err_m11: bool = False       # M11: Lỗi Vision (2 lần chụp thất bại / mã lạ)
    bypass_safety_m300: bool = False

    # Điểm Teaching & thông số Auto (HD20..HD32)
    teach_t1: int = 0               # HD20: Transfer vị trí 1 (Nhận hàng)
    teach_t2: int = 0               # HD22: Transfer vị trí 2 (Trả line 1)
    teach_t3: int = 0               # HD24: Transfer vị trí 3 (Trả line 2)
    transfer_auto_speed: int = 0    # HD26: Tốc độ Auto Transfer (Hz)
    transfer_auto_acc: int = 0      # HD28: Tăng/giảm tốc Auto Transfer (ms)
    teach_c1: int = 0               # HD30: Camera vị trí 1
    teach_c2: int = 0               # HD32: Camera vị trí 2
    camera_auto_speed: int = 0      # HD34: Tốc độ trục Camera (Hz)
    camera_auto_acc: int = 0        # HD36: Tăng/giảm tốc trục Camera (ms)
    time_after_x26: int = 0         # HD38 (0.1s)
    time_second_pass: int = 0       # HD40 (0.1s)
    time_long_clamp: int = 0        # HD42 (0.1s)

    # Chu trình Auto
    step_main: int = 0              # D100
    step_line2: int = 0             # D200
    line2_ready: bool = False       # M201
    vision_result: int = 0          # D110

    # IO cứng
    inputs: dict[str, bool] = field(default_factory=dict)
    outputs: dict[str, bool] = field(default_factory=dict)

    @property
    def emg_hw_ok(self) -> bool:
        """X20 = True nghĩa là nút EMG cứng đang KHÔNG bị nhấn (an toàn)."""
        return self.inputs.get("X20", False)

    @property
    def emg_active(self) -> bool:
        """True nếu đang ở trạng thái EMG (mềm M20 ON hoặc cứng X20 OFF)."""
        return self.emg_m20 or (not self.emg_hw_ok)


class Avi5Controller:
    """Bộ điều khiển máy AVI5 thông qua client Modbus Xinje."""

    def __init__(self, client: BaseXinjeClient) -> None:
        self.client = client
        self._op_lock = threading.Lock()

    @property
    def is_connected(self) -> bool:
        return bool(self.client.is_connected)

    def connect(self) -> None:
        self.client.connect()

    def disconnect(self) -> None:
        # Cố gắng tắt toàn bộ bit Jog trước khi ngắt kết nối
        try:
            if self.is_connected:
                self.stop_all_jog()
        except Exception:
            pass
        self.client.close()

    def __enter__(self) -> "Avi5Controller":
        self.connect()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.disconnect()

    # ------------------------------------------------------------------
    # Điều khiển Jog 2 trục (có khóa chéo chiều ngược nhau)
    # ------------------------------------------------------------------
    def _set_jog_pair(self, target_m: int, opposite_m: int, active: bool) -> None:
        if active:
            self._require_manual()
        with self._op_lock:
            if active:
                # Tắt chiều ngược lại trước khi bật chiều mong muốn
                self.client.write_m(opposite_m, False)
                # Bật watchdog trước khi bật jog (PLSF chạy liên tục tới khi bit tắt)
                self.client.write_m_multi(M_JOG_WATCH, [True, True])
                self.client.write_m(target_m, True)
            else:
                self.client.write_m(target_m, False)
                self.client.write_m(M_JOG_WATCH, False)

    def _require_manual(self) -> None:
        """Chỉ cho thao tác tay khi không Auto (D100 = 0), không lỗi (M20) và EMG cứng đã nhả (X20 ON)."""
        if self.client.read_m(M_EMG, 1)[0] or not self.client.read_x("X20")[0]:
            raise RuntimeError("Đang dừng khẩn, nhấn Reset trước")
        if self.client.read_d(D_STEP_MAIN, 1)[0]:
            raise RuntimeError("Đang chạy Auto, không thao tác tay được")

    def _require_homed(self) -> None:
        if not self.client.read_m(M_HOMED, 1)[0]:
            raise RuntimeError("Chưa về gốc, nhấn Reset trước")

    def jog_heartbeat(self) -> None:
        """Gọi mỗi JOG_HEARTBEAT_S giây trong lúc giữ jog; ngừng gọi 1s thì PLC tự dừng jog."""
        with self._op_lock:
            self.client.write_m_multi(M_JOG_WATCH, [True, True])

    def jog_transfer_pos(self, active: bool) -> None:
        """Điều khiển Jog trục Transfer + (M13)."""
        self._set_jog_pair(M_JOG_TRANSFER_POS, M_JOG_TRANSFER_NEG, active)

    def jog_transfer_neg(self, active: bool) -> None:
        """Điều khiển Jog trục Transfer - (M15)."""
        self._set_jog_pair(M_JOG_TRANSFER_NEG, M_JOG_TRANSFER_POS, active)

    def jog_camera_pos(self, active: bool) -> None:
        """Điều khiển Jog trục Camera + (M14)."""
        self._set_jog_pair(M_JOG_CAMERA_POS, M_JOG_CAMERA_NEG, active)

    def jog_camera_neg(self, active: bool) -> None:
        """Điều khiển Jog trục Camera - (M16)."""
        self._set_jog_pair(M_JOG_CAMERA_NEG, M_JOG_CAMERA_POS, active)

    def stop_all_jog(self) -> None:
        """Tắt đồng thời cả 4 bit Jog M13, M14, M15, M16 trong 1 frame FC15."""
        with self._op_lock:
            self.client.write_m_multi(M_JOG_TRANSFER_POS, [False, False, False, False])

    # ------------------------------------------------------------------
    # Nút chính: EMG (M20), Start (M21), Reset (M22)
    # ------------------------------------------------------------------
    def trigger_emg(self) -> None:
        """Kích hoạt dừng khẩn cấp: tắt toàn bộ Jog và bật M20=ON (chờ Reset để xóa)."""
        with self._op_lock:
            self.client.write_m_multi(M_JOG_TRANSFER_POS, [False, False, False, False])
            self.client.write_m(M_EMG, True)

    def clear_emg_only(self) -> None:
        """Xóa cờ EMG mềm M20=OFF (không kích hoạt timer về home T4=5s của M22)."""
        with self._op_lock:
            self.client.write_m(M_EMG, False)

    def press_reset(self) -> None:
        """Bắt đầu nhấn Reset (M22 = ON): xóa lỗi ngay; giữ đủ 5s thì PLC cho hai trục về gốc.

        Trong lúc giữ phải gọi jog_heartbeat() mỗi JOG_HEARTBEAT_S, ngừng 1s thì PLC tự bỏ Reset.
        """
        with self._op_lock:
            self.client.write_m_multi(M_JOG_TRANSFER_POS, [False, False, False, False])
            self.client.write_m_multi(M_JOG_WATCH, [True, True])
            self.client.write_m(M_RESET, True)

    def release_reset(self) -> None:
        """Nhả Reset (M22 = OFF)."""
        with self._op_lock:
            self.client.write_m(M_RESET, False)
            self.client.write_m(M_JOG_WATCH, False)

    def press_start(self, pulse_s: float = 0.0) -> None:
        """Kích nút Start M21=ON (PLC tự RST M21 sau khi chuyển sang Auto M100, M200)."""
        with self._op_lock:
            self.client.write_m_multi(M_JOG_TRANSFER_POS, [False, False, False, False])
            self.client.write_m(M_START, True)
        if pulse_s > 0:
            time.sleep(pulse_s)
            with self._op_lock:
                self.client.write_m(M_START, False)

    # ------------------------------------------------------------------
    # Test cơ cấu: ghi thẳng ngõ ra Y (van 2 đầu luôn ghi cả cặp)
    # ------------------------------------------------------------------
    def _set_pair(self, first: str, a: bool, b: bool) -> None:
        """Ghi 2 ngõ ra liền nhau, bắt đầu từ `first`, trong 1 frame."""
        self._require_manual()
        with self._op_lock:
            self.client.write_y_multi(first, [a, b])

    def stopper_in(self) -> None:
        self._set_pair("Y10", True, False)

    def stopper_out(self) -> None:
        self._set_pair("Y10", False, True)

    def clamp_short_in(self) -> None:
        self._set_pair("Y12", True, False)

    def clamp_short_out(self) -> None:
        self._set_pair("Y12", False, True)

    def clamp_long_in(self) -> None:
        self._set_pair("Y14", True, False)

    def clamp_long_out(self) -> None:
        self._set_pair("Y14", False, True)

    def set_camera_light(self, on: bool) -> None:
        self._require_manual()
        with self._op_lock:
            self.client.write_y("Y6", on)

    def conveyor_main(self, mode: str) -> None:
        """mode: 'fwd' | 'rev' | 'stop' (Y24 chạy, Y25 đảo chiều)."""
        self._set_pair("Y24", *self._conveyor_bits(mode))

    def conveyor_line2(self, mode: str) -> None:
        """mode: 'fwd' | 'rev' | 'stop' (Y16 chạy thuận, Y17 chạy nghịch)."""
        bits = {"fwd": (True, False), "rev": (False, True), "stop": (False, False)}
        if mode.lower() not in bits:
            raise ValueError(f"Chế độ băng tải phụ không hợp lệ: {mode}")
        self._set_pair("Y16", *bits[mode.lower()])

    @staticmethod
    def _conveyor_bits(mode: str) -> tuple[bool, bool]:
        bits = {"fwd": (True, False), "rev": (True, True), "stop": (False, False)}
        if mode.lower() not in bits:
            raise ValueError(f"Chế độ băng tải không hợp lệ: {mode}")
        return bits[mode.lower()]

    # ------------------------------------------------------------------
    def _get_point(self, key: str) -> tuple[str, int, int, int]:
        k = key.lower()
        if k not in TEACH_POINTS:
            raise ValueError(f"Điểm teach không hợp lệ: {key} (chọn: t1, t2, t3, c1, c2)")
        return TEACH_POINTS[k]

    def teach_point(self, key: str) -> None:
        """Lưu vị trí hiện tại (HSD0/HSD4) vào thanh ghi HD của điểm (M60..M64)."""
        self._require_manual()
        self._require_homed()
        _label, _hd, m_teach, _m_goto = self._get_point(key)
        with self._op_lock:
            self.client.write_m(m_teach, True)

    def goto_point(self, key: str) -> None:
        """Chạy thử Manual tới điểm đã teach (M70..M74; cần is_Manual & X20 & is_Homing)."""
        self._require_manual()
        self._require_homed()
        _label, _hd, _m_teach, m_goto = self._get_point(key)
        with self._op_lock:
            self.client.write_m_multi(M_JOG_TRANSFER_POS, [False, False, False, False])
            self.client.write_m(m_goto, True)

    def write_teach_value(self, key: str, pulses: int) -> None:
        """Ghi trực tiếp tọa độ xung (32-bit signed) vào thanh ghi HD của điểm."""
        self._require_manual()
        _label, hd_reg, _m_teach, _m_goto = self._get_point(key)
        with self._op_lock:
            self.client.write_hd_dint(hd_reg, int(pulses))

    def write_transfer_auto_params(self, speed_hz: int, acc_ms: int) -> None:
        """Ghi tốc độ (HD26, Hz) & thời gian tăng/giảm tốc (HD28, ms) Auto trục Transfer."""
        self._require_manual()
        if speed_hz <= 0 or acc_ms <= 0:
            raise ValueError("Tốc độ và thời gian tăng/giảm tốc phải > 0.")
        with self._op_lock:
            self.client.write_hd_dint(HD_TRANSFER_AUTO_SPEED, int(speed_hz))
            self.client.write_hd_dint(HD_TRANSFER_AUTO_ACC, int(acc_ms))

    def write_camera_auto_params(self, speed_hz: int, acc_ms: int) -> None:
        """Ghi tốc độ (HD34, Hz) & thời gian tăng/giảm tốc (HD36, ms) trục Camera."""
        self._require_manual()
        if speed_hz <= 0 or acc_ms <= 0:
            raise ValueError("Tốc độ và thời gian tăng/giảm tốc phải > 0.")
        with self._op_lock:
            self.client.write_hd_dint(HD_CAMERA_AUTO_SPEED, int(speed_hz))
            self.client.write_hd_dint(HD_CAMERA_AUTO_ACC, int(acc_ms))

    def write_cycle_times(self, after_x26: float, second_pass: float, long_clamp: float) -> None:
        """Ghi 3 thời gian định vị (giây, 0.1..60) vào HD38/HD40/HD42."""
        self._require_manual()
        values = [round(v * 10) for v in (after_x26, second_pass, long_clamp)]
        if not all(1 <= v <= 600 for v in values):
            raise ValueError("Thời gian phải từ 0.1 đến 60 giây.")
        with self._op_lock:
            for reg, value in zip((HD_TIME_AFTER_X26, HD_TIME_SECOND_PASS, HD_TIME_LONG_CLAMP), values):
                self.client.write_register(hd_addr(reg), value)

    # ------------------------------------------------------------------
    # Đọc toàn bộ trạng thái máy theo từng cụm (tối ưu số frame Modbus)
    # ------------------------------------------------------------------
    def read_status(self) -> MachineStatus:
        with self._op_lock:
            # 1) M0..M22 (23 bit)
            m_low = self.client.read_m(0, 23)
            # 2) M201
            m_l2 = self.client.read_m(M_L2_READY, 1)
            # 4) M300 (1 bit)
            m_300 = self.client.read_m(M_BYPASS_SAFETY, 1)
            # 5) D100..D110 và D200
            d_state = self.client.read_d(D_STEP_MAIN, D_VISION_RESULT - D_STEP_MAIN + 1)
            d_line2 = self.client.read_d(D_STEP_LINE2, 1)
            # 6) HSD0..HSD5 (3 cặp 32-bit: HSD0=Transfer, HSD4=Camera)
            hsd_vals = self.client.read_hsd_dint(HSD_TRANSFER_POS, 3)
            # 7) HD20..HD37 (9 cặp 32-bit: T1, T2, T3, Speed, Acc, C1, C2, Speed cam, Acc cam)
            hd_teach = self.client.read_hd_dints(HD_TEACH_T1, 9)
            times = self.client.read_holding_registers(hd_addr(HD_TIME_AFTER_X26), 5)  # HD38..HD42
            # 8) X0..X30 (25 bit liên tiếp theo bát phân: 0..24)
            x_raw = self.client.read_x("X0", 25)
            # 9) Y0..Y25 (22 bit liên tiếp theo bát phân: 0..21)
            y_raw = self.client.read_y("Y0", 22)

        inputs = {
            name: x_raw[parse_octal_io(name)]
            for name in INPUT_MAP
            if parse_octal_io(name) < len(x_raw)
        }
        outputs = {
            name: y_raw[parse_octal_io(name)]
            for name in OUTPUT_MAP
            if parse_octal_io(name) < len(y_raw)
        }

        return MachineStatus(
            transfer_pos=hsd_vals[0],
            camera_pos=hsd_vals[2],  # HSD4 = offset 2 double-word từ HSD0
            jog_transfer_pos=m_low[M_JOG_TRANSFER_POS],
            jog_transfer_neg=m_low[M_JOG_TRANSFER_NEG],
            jog_camera_pos=m_low[M_JOG_CAMERA_POS],
            jog_camera_neg=m_low[M_JOG_CAMERA_NEG],
            emg_m20=m_low[M_EMG],
            start_m21=m_low[M_START],
            reset_m22=m_low[M_RESET],
            homing_m1=m_low[M_HOME],
            homed=self.client.read_m(M_HOMED, 1)[0],
            taught=m_low[M_TAUGHT],
            vision_trigger_m0=m_low[M_TRIGGER_VISION],
            vision_attempt1_m10=m_low[M_CHECK_VISION_2],
            vision_err_m11=m_low[M_VISION_ERR],
            bypass_safety_m300=m_300[0],
            teach_t1=hd_teach[0],
            teach_t2=hd_teach[1],
            teach_t3=hd_teach[2],
            transfer_auto_speed=hd_teach[3],
            transfer_auto_acc=hd_teach[4],
            camera_auto_speed=hd_teach[7],
            camera_auto_acc=hd_teach[8],
            time_after_x26=times[0],
            time_second_pass=times[2],
            time_long_clamp=times[4],
            teach_c1=hd_teach[5],
            teach_c2=hd_teach[6],
            step_main=d_state[0],
            step_line2=d_line2[0],
            line2_ready=m_l2[0],
            vision_result=d_state[D_VISION_RESULT - D_STEP_MAIN],
            inputs=inputs,
            outputs=outputs,
        )
