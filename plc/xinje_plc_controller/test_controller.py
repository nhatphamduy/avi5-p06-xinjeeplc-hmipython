"""Kiểm thử tự động cho driver Modbus TCP/RTU, ánh xạ Xinje XD5E, và Avi5Controller.

Bao gồm:
1. Kiểm tra quy đổi địa chỉ M, X (octal), Y (octal), D, HD, HSD.
2. Kiểm tra CRC16 Modbus RTU & mã hóa/giải mã 32-bit.
3. Chạy 1 Modbus TCP server loopback giả lập Xinje XD5E và kiểm tra toàn bộ
   luồng kết nối socket thật, Jog +/- khóa chéo, stop_all_jog, EMG, Start, Reset,
   đọc vị trí HSD0/HSD4, điều khiển xi lanh/đèn/băng tải qua thanh ghi D.
4. Chạy ladder PLC1.xdp trên PLC mô phỏng: jog, teaching, chu trình 2 điểm camera, lỗi vision.
"""

from __future__ import annotations

import socket
import struct
import threading
import csv
import tempfile
import unittest
from datetime import datetime, timedelta
from pathlib import Path

from controller import Avi5Controller
from event_log import MachineLogger
from plc_sim import LadderSimClient
from plc_map import (
    MODBUS_BASE_D,
    MODBUS_BASE_HD,
    MODBUS_BASE_HSD,
    MODBUS_BASE_M,
    MODBUS_BASE_X,
    MODBUS_BASE_Y,
    M_EMG,
    M_JOG_WATCH,
    M_JOG_CAMERA_NEG,
    M_JOG_CAMERA_POS,
    M_JOG_TRANSFER_NEG,
    M_JOG_TRANSFER_POS,
    M_RESET,
    M_START,
    d_addr,
    hd_addr,
    hsd_addr,
    m_addr,
    parse_octal_io,
    x_addr,
    y_addr,
)
from xinje_modbus import (
    XinjeModbusTCPClient,
    _crc16_modbus,
    _i32_to_u16_pair,
    _pack_coils,
    _u16_pair_to_i32,
    _unpack_coils,
)


class _LoopbackModbusServer:
    """Server Modbus TCP tối giản hỗ trợ FC01, FC02, FC03, FC05, FC06, FC0F, FC10."""

    def __init__(self) -> None:
        self.coils: dict[int, bool] = {}
        self.inputs: dict[int, bool] = {x_addr("X20"): True, x_addr("X0"): True}
        self.regs: dict[int, int] = {}
        # Đặt sẵn HSD0 = 123456, HSD4 = -7890 (32-bit low-word trước)
        lo_t, hi_t = _i32_to_u16_pair(123456)
        self.regs[hsd_addr(0)] = lo_t
        self.regs[hsd_addr(1)] = hi_t
        lo_c, hi_c = _i32_to_u16_pair(-7890)
        self.regs[hsd_addr(4)] = lo_c
        self.regs[hsd_addr(5)] = hi_c

        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.bind(("127.0.0.1", 0))
        self._sock.listen(1)
        self.port = self._sock.getsockname()[1]
        self._stop = False
        self._thread = threading.Thread(target=self._serve, daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop = True
        try:
            self._sock.close()
        except OSError:
            pass
        self._thread.join(timeout=1.0)

    def _recv_exact(self, conn: socket.socket, n: int) -> bytes | None:
        buf = bytearray()
        while len(buf) < n:
            chunk = conn.recv(n - len(buf))
            if not chunk:
                return None
            buf.extend(chunk)
        return bytes(buf)

    def _serve(self) -> None:
        try:
            conn, _ = self._sock.accept()
        except OSError:
            return
        with conn:
            while not self._stop:
                mbap = self._recv_exact(conn, 7)
                if not mbap:
                    break
                tid, proto, length, uid = struct.unpack(">HHHB", mbap)
                pdu = self._recv_exact(conn, length - 1)
                if not pdu:
                    break
                resp_pdu = self._handle(pdu)
                resp_mbap = struct.pack(">HHHB", tid, proto, len(resp_pdu) + 1, uid)
                conn.sendall(resp_mbap + resp_pdu)

    def _handle(self, pdu: bytes) -> bytes:
        fc = pdu[0]
        if fc == 0x01:
            addr, count = struct.unpack(">HH", pdu[1:5])
            vals = [self.coils.get(addr + i, False) for i in range(count)]
            data = _pack_coils(vals)
            return struct.pack(">BB", fc, len(data)) + data
        if fc == 0x02:
            addr, count = struct.unpack(">HH", pdu[1:5])
            vals = [self.inputs.get(addr + i, False) for i in range(count)]
            data = _pack_coils(vals)
            return struct.pack(">BB", fc, len(data)) + data
        if fc == 0x03:
            addr, count = struct.unpack(">HH", pdu[1:5])
            vals = [self.regs.get(addr + i, 0) for i in range(count)]
            return struct.pack(">BB", fc, count * 2) + struct.pack(f">{count}H", *vals)
        if fc == 0x05:
            addr, val = struct.unpack(">HH", pdu[1:5])
            self.coils[addr] = val == 0xFF00
            return pdu[:5]
        if fc == 0x06:
            addr, val = struct.unpack(">HH", pdu[1:5])
            self.regs[addr] = val
            return pdu[:5]
        if fc == 0x0F:
            addr, count, _bc = struct.unpack(">HHB", pdu[1:6])
            vals = _unpack_coils(pdu[6:], count)
            for i, v in enumerate(vals):
                self.coils[addr + i] = v
            return struct.pack(">BHH", fc, addr, count)
        if fc == 0x10:
            addr, count, _bc = struct.unpack(">HHB", pdu[1:6])
            vals = struct.unpack(f">{count}H", pdu[6 : 6 + count * 2])
            for i, v in enumerate(vals):
                self.regs[addr + i] = v
            return struct.pack(">BHH", fc, addr, count)
        return struct.pack(">BB", fc | 0x80, 1)


class TestXinjeController(unittest.TestCase):
    def test_address_mapping(self) -> None:
        self.assertEqual(m_addr(13), MODBUS_BASE_M + 13)
        self.assertEqual(parse_octal_io("X7"), 7)
        self.assertEqual(parse_octal_io("X10"), 8)
        self.assertEqual(parse_octal_io("X20"), 16)
        self.assertEqual(parse_octal_io("X27"), 23)
        self.assertEqual(x_addr("X20"), MODBUS_BASE_X + 16)
        self.assertEqual(y_addr("Y24"), MODBUS_BASE_Y + 20)
        self.assertEqual(d_addr(110), MODBUS_BASE_D + 110)
        self.assertEqual(hd_addr(10), MODBUS_BASE_HD + 10)
        self.assertEqual(hsd_addr(4), MODBUS_BASE_HSD + 4)

    def test_32bit_and_crc(self) -> None:
        for val in (0, 1, -1, 123456, -2350000, 2147483647, -2147483648):
            lo, hi = _i32_to_u16_pair(val)
            self.assertEqual(_u16_pair_to_i32(lo, hi), val)
        # Vector chuẩn Modbus RTU CRC16: 01 03 00 00 00 02 -> C4 0B (little-endian 0x0BC4)
        self.assertEqual(_crc16_modbus(bytes([1, 3, 0, 0, 0, 2])), 0x0BC4)

    def test_tcp_loopback_end_to_end(self) -> None:
        server = _LoopbackModbusServer()
        try:
            client = XinjeModbusTCPClient("127.0.0.1", server.port, unit_id=1)
            with Avi5Controller(client) as ctrl:
                st = ctrl.read_status()
                self.assertEqual(st.transfer_pos, 123456)
                self.assertEqual(st.camera_pos, -7890)
                self.assertTrue(st.emg_hw_ok)
                self.assertTrue(st.inputs["X0"])

                server.coils[m_addr(31)] = True  # đã về gốc
                # Khóa chéo Jog Transfer
                ctrl.jog_transfer_pos(True)
                self.assertTrue(server.coils[m_addr(M_JOG_TRANSFER_POS)])
                self.assertFalse(server.coils.get(m_addr(M_JOG_TRANSFER_NEG), False))
                ctrl.jog_transfer_neg(True)
                self.assertFalse(server.coils[m_addr(M_JOG_TRANSFER_POS)])
                self.assertTrue(server.coils[m_addr(M_JOG_TRANSFER_NEG)])

                # Khóa chéo Jog Camera
                ctrl.jog_camera_pos(True)
                ctrl.jog_camera_neg(True)
                self.assertFalse(server.coils[m_addr(M_JOG_CAMERA_POS)])
                self.assertTrue(server.coils[m_addr(M_JOG_CAMERA_NEG)])

                # Dừng toàn bộ Jog
                ctrl.stop_all_jog()
                for m in (M_JOG_TRANSFER_POS, M_JOG_CAMERA_POS, M_JOG_TRANSFER_NEG, M_JOG_CAMERA_NEG):
                    self.assertFalse(server.coils.get(m_addr(m), False))

                # EMG phải tắt hết Jog và bật M20
                ctrl.jog_transfer_pos(True)
                ctrl.trigger_emg()
                self.assertFalse(server.coils[m_addr(M_JOG_TRANSFER_POS)])
                self.assertTrue(server.coils[m_addr(M_EMG)])

                # Reset / Start
                ctrl.press_reset()
                self.assertTrue(server.coils[m_addr(M_RESET)])
                ctrl.press_start()
                self.assertTrue(server.coils[m_addr(M_START)])

                server.coils[m_addr(M_EMG)] = False  # server giả không chạy ladder
                # Test lệnh cơ cấu (ngõ ra Y)
                ctrl.stopper_in()
                self.assertTrue(server.coils[y_addr("Y10")])
                self.assertFalse(server.coils[y_addr("Y11")])
                ctrl.conveyor_main("rev")
                self.assertTrue(server.coils[y_addr("Y24")] and server.coils[y_addr("Y25")])

                # Test 32-bit HD write/read & Teaching / Auto params
                ctrl.write_teach_value("t1", 1200)
                ctrl.write_teach_value("t2", 100000)
                ctrl.write_teach_value("t3", 2350000)
                ctrl.write_teach_value("c1", 10000)
                ctrl.write_teach_value("c2", 15000)
                ctrl.write_transfer_auto_params(80000, 250)
                ctrl.write_camera_auto_params(8000, 200)
                st_t = ctrl.read_status()
                self.assertEqual(st_t.teach_t1, 1200)
                self.assertEqual(st_t.teach_t2, 100000)
                self.assertEqual(st_t.teach_t3, 2350000)
                self.assertEqual(st_t.transfer_auto_speed, 80000)
                self.assertEqual(st_t.transfer_auto_acc, 250)
                self.assertEqual((st_t.camera_auto_speed, st_t.camera_auto_acc), (8000, 200))
                self.assertEqual(st_t.teach_c1, 10000)
                self.assertEqual(st_t.teach_c2, 15000)

                # Test Teach/GoTo bit triggers (M60, M71) & Vision error M11
                ctrl.teach_point("t1")
                self.assertTrue(server.coils[m_addr(60)])
                ctrl.goto_point("t2")
                self.assertTrue(server.coils[m_addr(71)])
                server.coils[m_addr(11)] = True
                self.assertTrue(ctrl.read_status().vision_err_m11)

                # Để lại 1 jog ON để xác nhận disconnect() tự tắt Jog
                ctrl.jog_camera_pos(True)
            for m in (M_JOG_TRANSFER_POS, M_JOG_CAMERA_POS, M_JOG_TRANSFER_NEG, M_JOG_CAMERA_NEG):
                self.assertFalse(server.coils.get(m_addr(m), False))
        finally:
            server.close()


class TestLadderSim(unittest.TestCase):
    """Chạy ladder thật trong .xdp theo thời gian mô phỏng (không chờ thời gian thực)."""

    def setUp(self) -> None:
        self.sim = LadderSimClient()
        self.ctrl = Avi5Controller(self.sim)
        self.sim.tick(0.1)

    def home(self, hold: float = 5.6) -> None:
        """Nhấn giữ Reset như trên HMI rồi nhả, chờ về gốc xong."""
        self.ctrl.press_reset()
        for _ in range(round(hold / 0.2)):
            self.sim.tick(0.2)
            self.ctrl.jog_heartbeat()
        self.ctrl.release_reset()
        self.sim.tick(1.4)

    def status(self, seconds: float = 0.05):
        self.sim.tick(seconds)
        return self.ctrl.read_status()

    def start_auto(self) -> None:
        self.home()
        self.assertTrue(self.status().inputs["X0"])
        self.ctrl.press_start()
        self.assertEqual(self.status(0.02).step_main // 10, 1)

    def wait(self, condition, seconds: float):
        for _ in range(int(seconds / 0.05)):
            st = self.status()
            if condition(st):
                return st
        self.fail(f"Quá {seconds}s, D100={st.step_main} D200={st.step_line2} D110={st.vision_result}")

    def test_jog_teach_goto(self) -> None:
        self.start_auto()
        self.ctrl.trigger_emg()
        self.assertEqual(self.status().step_main, 0)  # PLC cần 1 vòng quét để nhận EMG
        self.ctrl.clear_emg_only()
        self.home()
        self.ctrl.jog_transfer_pos(True)
        st = self.status(0.5)
        self.ctrl.jog_transfer_pos(False)
        self.assertGreater(st.transfer_pos, 0)
        self.ctrl.teach_point("t2")
        st = self.status()
        self.assertEqual(st.teach_t2, st.transfer_pos)
        self.ctrl.goto_point("t1")
        self.assertEqual(self.status(3.0).transfer_pos, st.teach_t1)

    def test_jog_watchdog(self) -> None:
        self.ctrl.jog_camera_pos(True)
        for _ in range(8):
            self.sim.tick(0.2)
            self.ctrl.jog_heartbeat()
        self.assertTrue(self.status().jog_camera_pos)
        st = self.status(1.5)  # HMI ngừng gửi heartbeat
        self.assertFalse(st.jog_camera_pos)
        self.assertEqual(self.status(0.5).camera_pos, st.camera_pos)

    def test_cycle_both_lines(self) -> None:
        for result, target in ((1, "teach_t2"), (2, "teach_t3")):
            with self.subTest(result=result):
                self.setUp()
                self.sim.set_vision([result])
                self.start_auto()
                st = self.wait(lambda s: s.step_main == 46, 90)
                self.assertEqual(st.transfer_pos, getattr(st, target))
                st = self.wait(lambda s: s.step_main // 10 == 2, 30)
                self.assertFalse(st.emg_m20)

    def test_receive_position_default_and_no_x3(self) -> None:
        self.sim.machine.stuck_x3 = True
        self.start_auto()
        st = self.wait(lambda s: s.step_main == 23, 30)
        self.assertEqual((st.teach_t1, st.transfer_pos), (10, 10))
        self.assertFalse(st.inputs["X3"])

    def test_interlock_signals_reach_hmi(self) -> None:
        for value in (1, 0):
            self.sim.plc.mem["X30"] = value
            self.assertEqual(self.status().inputs["X30"], bool(value))

    def test_cycle_times_setting(self) -> None:
        def read():
            st = self.status()
            return st.time_after_x26, st.time_second_pass, st.time_long_clamp

        self.assertEqual(read(), (10, 10, 50))
        self.ctrl.write_cycle_times(2.0, 0.5, 7.0)
        self.assertEqual(read(), (20, 5, 70))
        with self.assertRaises(ValueError):
            self.ctrl.write_cycle_times(0, 1, 5)
        self.start_auto()
        for step, seconds in ((23, 2.0), (26, 7.0), (29, 0.5)):
            self.wait(lambda s: s.step_main == step, 40)
            start = self.sim.plc.scan_count
            while self.sim.plc.mem["D100"] == step:
                if step == 23 and not self.sim.plc.mem.get("X26"):
                    start = self.sim.plc.scan_count  # chỉ đếm từ lúc X26 ON
                self.sim.tick(0.01)
            self.assertAlmostEqual((self.sim.plc.scan_count - start) * 0.01, seconds, delta=0.1)

    def test_camera_speed_setting(self) -> None:
        st = self.status()
        self.assertEqual((st.camera_auto_speed, st.camera_auto_acc), (10000, 300))
        self.home()
        self.ctrl.write_camera_auto_params(5000, 200)
        self.ctrl.goto_point("c1")
        self.sim.tick(0.5)
        self.assertEqual((self.sim.plc.mem["HD12"], self.sim.plc.mem["HD14"]), (5000, 200))
        self.assertAlmostEqual(self.status(0.0).camera_pos, 2500, delta=300)

    def test_position_twice_before_camera(self) -> None:
        self.start_auto()
        seen: list[tuple] = []
        for _ in range(6000):
            self.sim.tick(0.01)
            m = self.sim.plc.mem
            step = m.get("D100", 0)
            state = (m.get("Y12", 0), m.get("Y14", 0), m.get("Y24", 0))  # kẹp ngắn vào, kẹp dài vào, băng
            if 23 <= step < 35 and (not seen or seen[-1][1] != state):
                seen.append((self.sim.plc.scan_count, state))
            if step == 35:
                break
        states = [s for _, s in seen]
        one_pass = [(1, 0, 0), (1, 1, 0), (1, 0, 0)]  # ngắn vào, dài vào, dài nhả
        self.assertEqual(states, [(0, 0, 1), *one_pass, (0, 0, 0), (0, 0, 1), (0, 0, 0), *one_pass])
        seconds = [(b[0] - a[0]) * 0.01 for a, b in zip(seen, seen[1:])]
        for index in (2, 8):  # kẹp dài giữ 5s
            self.assertAlmostEqual(seconds[index], 5.0, delta=0.1)
        self.assertAlmostEqual(seconds[5], 1.0, delta=0.1)  # băng quay thêm 1s

    def test_retake_at_point_2(self) -> None:
        self.sim.set_vision([3, 1], repeat=False)
        self.start_auto()
        st = self.wait(lambda s: s.vision_trigger_m0, 40)
        self.assertEqual(st.camera_pos, st.teach_c1)
        st = self.wait(lambda s: s.vision_trigger_m0 and not s.vision_attempt1_m10, 20)
        self.assertEqual(st.camera_pos, st.teach_c2)
        st = self.wait(lambda s: s.step_main // 10 == 4, 20)
        self.assertFalse(st.vision_err_m11)

    def test_emg_wins_over_latched_reset(self) -> None:
        for moment in (2, 12, 25):
            with self.subTest(reset_in_auto_at=moment):
                self.setUp()
                self.start_auto()
                self.status(moment)
                self.ctrl.press_reset()  # nhấn nhầm lúc đang Auto: M22 giữ ON
                self.status(0.2)
                self.ctrl.trigger_emg()
                st = self.status(0.2)
                self.assertTrue(st.emg_m20)
                self.assertEqual(st.step_main, 0)
                self.assertFalse(st.outputs["Y24"])

    def test_emg_cancels_pending_homing(self) -> None:
        self.ctrl.press_reset()
        self.status(1.0)  # đang đợi T4 = 5s trước khi về gốc
        self.ctrl.trigger_emg()
        st = self.status(7.0)
        self.assertTrue(st.emg_m20)
        self.assertFalse(st.homing_m1)
        self.ctrl.press_reset()  # nhấn lại vẫn khôi phục được
        self.assertFalse(self.status(0.2).emg_m20)

    def test_no_manual_while_auto(self) -> None:
        self.start_auto()
        self.status(2.0)
        for call in (lambda: self.ctrl.jog_transfer_pos(True), lambda: self.ctrl.teach_point("t2"),
                     lambda: self.ctrl.goto_point("t3"), self.ctrl.stopper_in,
                     lambda: self.ctrl.set_camera_light(True), lambda: self.ctrl.write_teach_value("t2", 5)):
            with self.assertRaises(RuntimeError):
                call()
        before = self.status().teach_t2
        for bit in (13, 60, 61, 72):  # thiết bị khác ghi thẳng bit vào PLC
            self.sim.write_m(bit, True)
        self.status(0.1)
        self.assertEqual([self.sim.read_m(b, 1)[0] for b in (13, 60, 61, 72)], [False] * 4)
        self.assertEqual(self.status().teach_t2, before)

    def test_vision_error_stops_machine(self) -> None:

        for results in ([3, 3], [5]):
            with self.subTest(results=results):
                self.setUp()
                self.sim.set_vision(results)
                self.start_auto()
                st = self.wait(lambda s: s.vision_err_m11, 60)
                st = self.status(0.1)
                self.assertTrue(st.emg_m20)
                self.assertEqual(st.step_main, 0)
                self.assertFalse(st.outputs["Y24"])
                self.ctrl.press_reset()
                self.assertFalse(self.status().vision_err_m11)


class TestEventLog(unittest.TestCase):
    """Log sản phẩm / lỗi ghi từ trạng thái đọc được trên PLC mô phỏng."""

    setUp = TestLadderSim.setUp
    status = TestLadderSim.status
    home = TestLadderSim.home
    start_auto = TestLadderSim.start_auto

    def run_logged(self, logger, seconds: float, until=lambda st: False):
        for _ in range(int(seconds / 0.1)):
            st = self.status(0.1)
            self.clock += timedelta(seconds=0.1)
            logger.update(st, self.clock)
            if until(st):
                break
        return st

    def rows(self, folder, kind):
        path = Path(folder) / f"{kind}_2026-01-01.csv"
        with path.open(encoding="utf-8-sig", newline="") as f:
            return list(csv.DictReader(f))

    def test_product_and_error_rows(self) -> None:
        self.clock = datetime(2026, 1, 1, 8, 0, 0)
        with tempfile.TemporaryDirectory() as folder:
            logger = MachineLogger(Path(folder))
            self.sim.set_vision([1, 3, 2], repeat=False)
            self.start_auto()
            for _ in range(2):  # 2 sản phẩm
                self.run_logged(logger, 90, lambda s: s.step_main == 46)
                self.run_logged(logger, 30, lambda s: s.step_main // 10 == 2)
            first, second = self.rows(folder, "san_pham")
            self.assertEqual((first["Line"], first["Chụp lại"], first["Kết quả"]), ("1", "", "OK"))
            self.assertEqual((second["Line"], second["Chụp lại"], second["Kết quả"]), ("2", "Có", "OK"))
            self.assertTrue(first["Giờ vào"] and first["Giờ ra"] and float(first["Thời gian (s)"]) > 5)

            self.run_logged(logger, 90, lambda s: s.step_main == 26)
            self.sim.plc.mem["X20"] = 0
            self.run_logged(logger, 0.5)
            self.assertEqual(self.rows(folder, "san_pham")[-1]["Kết quả"], "Dừng giữa chừng")
            error = self.rows(folder, "loi")[-1]
            self.assertEqual((error["Lỗi"], error["Bước D100"]), ("Nhấn nút dừng khẩn (X20)", "26"))

    def test_stuck_cylinder_is_logged_once(self) -> None:
        self.clock = datetime(2026, 1, 1, 8, 0, 0)
        with tempfile.TemporaryDirectory() as folder:
            logger = MachineLogger(Path(folder))
            self.start_auto()
            self.sim.machine.CYLINDERS = tuple(c for c in self.sim.machine.CYLINDERS if c[0] != "Y12")
            self.run_logged(logger, 60)
            errors = self.rows(folder, "loi")
            self.assertEqual([(e["Lỗi"], e["Bước D100"]) for e in errors], [("Máy đứng chờ quá lâu", "25")])


class TestSafety(unittest.TestCase):
    """Điều kiện an toàn của PLC1.xdp trên PLC mô phỏng."""

    OUTPUTS = ("Y6", "Y10", "Y11", "Y12", "Y13", "Y14", "Y15", "Y16", "Y17", "Y20", "Y24", "Y25")

    setUp = TestLadderSim.setUp
    status = TestLadderSim.status
    home = TestLadderSim.home
    start_auto = TestLadderSim.start_auto
    wait = TestLadderSim.wait

    def io(self, name: str, value: int) -> None:
        self.sim.plc.mem[name] = value

    def assert_stopped(self) -> None:
        a = self.status(0.1)
        b = self.status(1.0)
        self.assertEqual((a.transfer_pos, a.camera_pos), (b.transfer_pos, b.camera_pos), "trục còn chạy")
        self.assertEqual([y for y in self.OUTPUTS if b.outputs.get(y)], [], "ngõ ra còn ON")
        self.assertTrue(b.emg_m20)
        self.assertEqual(b.step_main, 0)
        self.assertFalse(b.homed)

    def test_hard_emg_stops_and_latches(self) -> None:
        for moment in [0.2 + 1.3 * i for i in range(40)]:  # rải khắp chu trình
            with self.subTest(at=round(moment, 1)):
                self.setUp()
                self.sim.set_vision([2])
                self.start_auto()
                self.sim.tick(moment)
                self.io("X20", 0)
                self.assert_stopped()
                self.ctrl.press_reset()  # còn đang nhấn nút: Reset không có tác dụng
                self.assert_stopped()
                self.io("X20", 1)  # nhả nút: vẫn phải dừng cho tới khi Reset
                self.assert_stopped()
                self.ctrl.press_start()
                self.assert_stopped()
                with self.assertRaises(RuntimeError):
                    self.ctrl.jog_transfer_pos(True)
                for bit in (13, 65, 70, 73, 21):  # ghi thẳng bit vào PLC cũng không chạy
                    self.sim.write_m(bit, True)
                self.assert_stopped()

    def test_emg_during_homing(self) -> None:
        for moment in (1.0, 5.05, 5.2, 5.6):
            with self.subTest(at=moment):
                self.setUp()
                self.sim.plc.mem.update({"HSD0": 200000, "HSD4": 20000})
                self.io("X22", 1)
                self.sim.tick(moment)
                self.io("X20", 0)
                self.assert_stopped()

    def test_homing_needs_reset_held_5s(self) -> None:
        self.sim.plc.mem["HSD0"] = 200000
        for hold in (0.2, 2.0, 4.4):  # nhả sớm, lặp lại cũng không cộng dồn
            self.home(hold)
            st = self.status(2.0)
            self.assertEqual((st.homed, st.transfer_pos), (False, 200000), hold)
        self.ctrl.press_reset()  # HMI treo / mất kết nối: không còn heartbeat
        st = self.status(8.0)
        self.assertEqual((st.homed, st.reset_m22, st.transfer_pos), (False, False, 200000))
        self.sim.write_m(22, True)  # bit bị ép từ thiết bị khác, không có watchdog
        self.assertEqual(self.status(8.0).transfer_pos, 200000)
        self.sim.write_m(22, False)
        self.home()
        self.status(5.0)  # trục đang ở xa gốc, cần thêm thời gian chạy về
        self.assertTrue(self.status().homed)

    def test_hold_cabinet_reset_button(self) -> None:
        self.sim.plc.mem["HSD0"] = 200000
        self.io("X22", 1)
        self.sim.tick(4.5)
        self.io("X22", 0)
        self.assertEqual(self.status(3.0).transfer_pos, 200000)
        self.io("X22", 1)
        self.sim.tick(9.0)
        self.io("X22", 0)
        self.assertTrue(self.status().homed)

    def test_auto_requires_home_and_teaching(self) -> None:
        self.ctrl.press_start()
        self.assertEqual(self.status(1.0).step_main, 0)  # chưa về gốc
        self.setUp()
        self.io("HD24", 0)  # thiếu một điểm
        self.home()
        self.ctrl.press_start()
        self.assertEqual(self.status(1.0).step_main, 0)

    def test_losing_home_stops_auto(self) -> None:
        self.start_auto()
        self.sim.tick(3.0)
        self.io("is_Homing", 0)
        self.assert_stopped()

    def test_homing_waits_for_clamps_open(self) -> None:
        self.sim.plc.mem.update({"HSD0": 200000, "X13": 0})
        self.sim.machine.CYLINDERS = tuple(c for c in self.sim.machine.CYLINDERS if c[0] not in ("Y12", "Y13"))
        self.ctrl.press_reset()
        st = self.status(9.0)
        self.assertEqual(st.transfer_pos, 200000)
        self.assertFalse(st.homed)

    def test_safety_sensor(self) -> None:
        for step in (23, 26, 29, 32, 40, 44):
            with self.subTest(step=step):
                self.setUp()
                self.sim.set_vision([2])
                if step == 44:
                    self.sim.machine.intruder = False
                self.start_auto()
                if step == 44:
                    self.sim.write_m(27, False)
                    self.wait(lambda s: s.step_main == 40, 60)
                    self.io("X26", 0)
                else:
                    self.wait(lambda s: s.step_main == step, 60)
                self.sim.write_m(300, True)  # thiết bị ngoài không ép bỏ qua được
                self.sim.machine.intruder = True
                self.assert_stopped()

    def test_blocked_beam_during_delivery_times_out(self) -> None:
        self.sim.set_vision([1])
        self.start_auto()
        self.wait(lambda s: s.step_main == 46, 60)
        self.sim.machine.intruder = True
        st = self.wait(lambda s: s.emg_m20, 20)
        self.assertFalse(st.outputs["Y24"])

    def test_manual_goto_is_not_latched(self) -> None:
        self.home()
        self.sim.machine.CYLINDERS = ()
        self.io("X13", 0)  # đang kẹp: không được chạy trục transfer
        self.ctrl.goto_point("t2")
        self.assertEqual(self.status(1.0).transfer_pos, 0)
        self.io("X13", 1)
        self.assertEqual(self.status(3.0).transfer_pos, 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
