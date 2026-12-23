"""Driver Modbus TCP / RTU thuần Python cho PLC Xinje XD5E.

- Modbus TCP: dùng thư viện chuẩn `socket` (KHÔNG cần cài pymodbus).
- Modbus RTU: tùy chọn dùng `pyserial` (nếu kết nối qua RS232/RS485).
- Tích hợp `SimulatedXinjeClient` để chạy thử nghiệm không cần PLC thật.
"""

from __future__ import annotations

import socket
import struct
import threading
from typing import Protocol, Sequence

from plc_map import (
    DEFAULT_BAUDRATE,
    DEFAULT_MODBUS_PORT,
    DEFAULT_PARITY,
    DEFAULT_PLC_IP,
    DEFAULT_STOPBITS,
    DEFAULT_UNIT_ID,
    d_addr,
    hd_addr,
    hsd_addr,
    m_addr,
    x_addr,
    y_addr,
)


class ModbusError(RuntimeError):
    """Lỗi phản hồi giao thức Modbus."""


class XinjeConnectionError(ConnectionError):
    """Lỗi kết nối TCP/Serial tới PLC Xinje."""


_EXCEPTION_NAMES = {
    1: "Illegal Function",
    2: "Illegal Data Address",
    3: "Illegal Data Value",
    4: "Slave Device Failure",
    5: "Acknowledge",
    6: "Slave Device Busy",
    8: "Memory Parity Error",
}


def _crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def _pack_coils(values: Sequence[bool]) -> bytes:
    byte_count = (len(values) + 7) // 8
    buf = bytearray(byte_count)
    for i, val in enumerate(values):
        if val:
            buf[i // 8] |= 1 << (i % 8)
    return bytes(buf)


def _unpack_coils(raw: bytes, count: int) -> list[bool]:
    return [bool((raw[i // 8] >> (i % 8)) & 1) for i in range(count)]


def _u16_pair_to_i32(low_word: int, high_word: int, swap_words: bool = False) -> int:
    lo, hi = (high_word, low_word) if swap_words else (low_word, high_word)
    raw = ((hi & 0xFFFF) << 16) | (lo & 0xFFFF)
    if raw >= 0x80000000:
        raw -= 0x100000000
    return raw


def _i32_to_u16_pair(value: int, swap_words: bool = False) -> tuple[int, int]:
    raw = value & 0xFFFFFFFF
    lo = raw & 0xFFFF
    hi = (raw >> 16) & 0xFFFF
    return (hi, lo) if swap_words else (lo, hi)


class PLCTransport(Protocol):
    @property
    def is_connected(self) -> bool: ...

    def connect(self) -> None: ...
    def close(self) -> None: ...
    def read_coils(self, address: int, count: int) -> list[bool]: ...
    def read_discrete_inputs(self, address: int, count: int) -> list[bool]: ...
    def write_coil(self, address: int, value: bool) -> None: ...
    def write_coils(self, address: int, values: Sequence[bool]) -> None: ...
    def read_holding_registers(self, address: int, count: int) -> list[int]: ...
    def write_register(self, address: int, value: int) -> None: ...
    def write_registers(self, address: int, values: Sequence[int]) -> None: ...


class BaseXinjeClient:
    """Lớp cơ sở cung cấp các hàm đọc/ghi theo ký hiệu vùng nhớ PLC Xinje."""

    def __init__(self, swap_words: bool = False) -> None:
        self.swap_words = swap_words

    # --- M (Internal Relay) ---
    def read_m(self, start: int, count: int = 1) -> list[bool]:
        return self.read_coils(m_addr(start), count)  # type: ignore[attr-defined]

    def write_m(self, index: int, value: bool) -> None:
        self.write_coil(m_addr(index), bool(value))  # type: ignore[attr-defined]

    def write_m_multi(self, start: int, values: Sequence[bool]) -> None:
        self.write_coils(m_addr(start), [bool(v) for v in values])  # type: ignore[attr-defined]

    # --- X (Discrete Input, octal) ---
    def read_x(self, start_io: str, count: int = 1) -> list[bool]:
        return self.read_discrete_inputs(x_addr(start_io), count)  # type: ignore[attr-defined]

    # --- Y (Output Coil, octal) ---
    def read_y(self, start_io: str, count: int = 1) -> list[bool]:
        return self.read_coils(y_addr(start_io), count)  # type: ignore[attr-defined]

    def write_y(self, io: str, value: bool) -> None:
        self.write_coil(y_addr(io), bool(value))  # type: ignore[attr-defined]

    def write_y_multi(self, start_io: str, values: Sequence[bool]) -> None:
        self.write_coils(y_addr(start_io), [bool(v) for v in values])  # type: ignore[attr-defined]

    # --- D / HD / HSD (16-bit & 32-bit registers) ---
    def read_d(self, start: int, count: int = 1) -> list[int]:
        return self.read_holding_registers(d_addr(start), count)  # type: ignore[attr-defined]

    def write_d(self, index: int, value: int) -> None:
        self.write_register(d_addr(index), value & 0xFFFF)  # type: ignore[attr-defined]

    def read_hd_dint(self, start: int) -> int:
        regs = self.read_holding_registers(hd_addr(start), 2)  # type: ignore[attr-defined]
        return _u16_pair_to_i32(regs[0], regs[1], self.swap_words)

    def read_hd_dints(self, start: int, count: int) -> list[int]:
        regs = self.read_holding_registers(hd_addr(start), count * 2)  # type: ignore[attr-defined]
        return [
            _u16_pair_to_i32(regs[i * 2], regs[i * 2 + 1], self.swap_words)
            for i in range(count)
        ]

    def write_hd_dint(self, start: int, value: int) -> None:
        pair = _i32_to_u16_pair(value, self.swap_words)
        self.write_registers(hd_addr(start), pair)  # type: ignore[attr-defined]

    def read_hsd_dint(self, start: int, count: int = 1) -> list[int]:
        regs = self.read_holding_registers(hsd_addr(start), count * 2)  # type: ignore[attr-defined]
        return [
            _u16_pair_to_i32(regs[i * 2], regs[i * 2 + 1], self.swap_words)
            for i in range(count)
        ]


class XinjeModbusTCPClient(BaseXinjeClient):
    """Modbus TCP client thuần socket cho PLC Xinje XD5E (port 502)."""

    def __init__(
        self,
        host: str = DEFAULT_PLC_IP,
        port: int = DEFAULT_MODBUS_PORT,
        unit_id: int = DEFAULT_UNIT_ID,
        timeout: float = 2.0,
        swap_words: bool = False,
    ) -> None:
        super().__init__(swap_words=swap_words)
        self.host = host
        self.port = int(port)
        self.unit_id = int(unit_id)
        self.timeout = float(timeout)
        self._sock: socket.socket | None = None
        self._tid = 0
        self._lock = threading.Lock()

    @property
    def is_connected(self) -> bool:
        return self._sock is not None

    def connect(self) -> None:
        with self._lock:
            self._close_locked()
            try:
                sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
                sock.settimeout(self.timeout)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self._sock = sock
            except OSError as exc:
                raise XinjeConnectionError(
                    f"Không thể kết nối Modbus TCP tới {self.host}:{self.port} ({exc})"
                ) from exc

    def close(self) -> None:
        with self._lock:
            self._close_locked()

    def _close_locked(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    def _recv_exact(self, sock: socket.socket, size: int) -> bytes:
        chunks = bytearray()
        while len(chunks) < size:
            data = sock.recv(size - len(chunks))
            if not data:
                raise XinjeConnectionError("PLC đã đóng kết nối TCP.")
            chunks.extend(data)
        return bytes(chunks)

    def _transact(self, pdu: bytes) -> bytes:
        with self._lock:
            sock = self._sock
            if sock is None:
                raise XinjeConnectionError("Chưa kết nối tới PLC.")
            self._tid = (self._tid + 1) & 0xFFFF
            tid = self._tid
            mbap = struct.pack(">HHHB", tid, 0, len(pdu) + 1, self.unit_id)
            try:
                sock.sendall(mbap + pdu)
                resp_mbap = self._recv_exact(sock, 7)
                r_tid, r_proto, r_len, _r_uid = struct.unpack(">HHHB", resp_mbap)
                if r_proto != 0 or r_len < 2:
                    raise ModbusError(f"Gói phản hồi Modbus TCP không hợp lệ (len={r_len}).")
                resp_pdu = self._recv_exact(sock, r_len - 1)
                if r_tid != tid:
                    raise ModbusError(f"Sai Transaction ID: gửi {tid}, nhận {r_tid}.")
            except OSError as exc:
                self._close_locked()
                raise XinjeConnectionError(f"Mất kết nối TCP tới PLC: {exc}") from exc

            fc_sent = pdu[0]
            fc_resp = resp_pdu[0]
            if fc_resp == (fc_sent | 0x80):
                code = resp_pdu[1] if len(resp_pdu) > 1 else -1
                name = _EXCEPTION_NAMES.get(code, "Unknown")
                raise ModbusError(f"PLC trả lỗi Modbus FC=0x{fc_sent:02X}, code={code} ({name}).")
            if fc_resp != fc_sent:
                raise ModbusError(f"Sai Function Code: gửi 0x{fc_sent:02X}, nhận 0x{fc_resp:02X}.")
            return resp_pdu

    # --- Standard Modbus Functions ---
    def read_coils(self, address: int, count: int) -> list[bool]:
        pdu = struct.pack(">BHH", 0x01, address, count)
        resp = self._transact(pdu)
        return _unpack_coils(resp[2:], count)

    def read_discrete_inputs(self, address: int, count: int) -> list[bool]:
        pdu = struct.pack(">BHH", 0x02, address, count)
        resp = self._transact(pdu)
        return _unpack_coils(resp[2:], count)

    def read_holding_registers(self, address: int, count: int) -> list[int]:
        pdu = struct.pack(">BHH", 0x03, address, count)
        resp = self._transact(pdu)
        raw = resp[2:]
        return list(struct.unpack(f">{count}H", raw[: count * 2]))

    def write_coil(self, address: int, value: bool) -> None:
        val = 0xFF00 if value else 0x0000
        pdu = struct.pack(">BHH", 0x05, address, val)
        self._transact(pdu)

    def write_register(self, address: int, value: int) -> None:
        pdu = struct.pack(">BHH", 0x06, address, value & 0xFFFF)
        self._transact(pdu)

    def write_coils(self, address: int, values: Sequence[bool]) -> None:
        payload = _pack_coils(values)
        pdu = struct.pack(">BHHB", 0x0F, address, len(values), len(payload)) + payload
        self._transact(pdu)

    def write_registers(self, address: int, values: Sequence[int]) -> None:
        count = len(values)
        payload = struct.pack(f">{count}H", *(v & 0xFFFF for v in values))
        pdu = struct.pack(">BHHB", 0x10, address, count, len(payload)) + payload
        self._transact(pdu)


class XinjeModbusRTUClient(BaseXinjeClient):
    """Modbus RTU client qua pyserial (RS232/RS485) cho PLC Xinje."""

    def __init__(
        self,
        port: str,
        baudrate: int = DEFAULT_BAUDRATE,
        parity: str = DEFAULT_PARITY,
        stopbits: int = DEFAULT_STOPBITS,
        unit_id: int = DEFAULT_UNIT_ID,
        timeout: float = 0.8,
        swap_words: bool = False,
    ) -> None:
        super().__init__(swap_words=swap_words)
        self.port = port
        self.baudrate = int(baudrate)
        self.parity = parity
        self.stopbits = int(stopbits)
        self.unit_id = int(unit_id)
        self.timeout = float(timeout)
        self._ser = None
        self._lock = threading.Lock()

    @property
    def is_connected(self) -> bool:
        return self._ser is not None and bool(self._ser.is_open)

    def connect(self) -> None:
        try:
            import serial  # type: ignore[import-untyped]
        except ImportError as exc:
            raise XinjeConnectionError(
                "Chưa cài pyserial. Chạy: pip install pyserial"
            ) from exc
        with self._lock:
            self._close_locked()
            try:
                self._ser = serial.Serial(
                    port=self.port,
                    baudrate=self.baudrate,
                    bytesize=8,
                    parity=self.parity,
                    stopbits=self.stopbits,
                    timeout=self.timeout,
                )
            except Exception as exc:
                raise XinjeConnectionError(f"Không thể mở cổng {self.port}: {exc}") from exc

    def close(self) -> None:
        with self._lock:
            self._close_locked()

    def _close_locked(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def _read_exact(self, size: int) -> bytes:
        ser = self._ser
        buf = bytearray()
        while len(buf) < size:
            chunk = ser.read(size - len(buf))
            if not chunk:
                raise XinjeConnectionError("Timeout khi đọc phản hồi Modbus RTU.")
            buf.extend(chunk)
        return bytes(buf)

    def _transact(self, pdu: bytes, expected_len: int | None = None) -> bytes:
        with self._lock:
            ser = self._ser
            if ser is None or not ser.is_open:
                raise XinjeConnectionError("Chưa mở cổng Serial tới PLC.")
            frame = bytes([self.unit_id]) + pdu
            crc = _crc16_modbus(frame)
            frame += struct.pack("<H", crc)
            try:
                ser.reset_input_buffer()
                ser.write(frame)
                ser.flush()
                head = self._read_exact(2)
                r_uid, fc_resp = head[0], head[1]
                if r_uid != self.unit_id:
                    raise ModbusError(f"Sai Station ID: gửi {self.unit_id}, nhận {r_uid}.")
                fc_sent = pdu[0]
                if fc_resp == (fc_sent | 0x80):
                    rest = self._read_exact(3)  # exc_code + crc
                    code = rest[0]
                    name = _EXCEPTION_NAMES.get(code, "Unknown")
                    raise ModbusError(f"PLC lỗi RTU FC=0x{fc_sent:02X}, code={code} ({name}).")
                if fc_resp in (0x01, 0x02, 0x03):
                    bc = self._read_exact(1)[0]
                    body = self._read_exact(bc)
                    crc_bytes = self._read_exact(2)
                    full = head + bytes([bc]) + body
                else:
                    rest = self._read_exact((expected_len or 6) - 2)
                    body = rest[:-2]
                    crc_bytes = rest[-2:]
                    full = head + body
                recv_crc = struct.unpack("<H", crc_bytes)[0]
                calc_crc = _crc16_modbus(full)
                if recv_crc != calc_crc:
                    raise ModbusError(f"Sai CRC16 RTU (nhận 0x{recv_crc:04X}, tính 0x{calc_crc:04X}).")
                return full[1:]
            except (ModbusError, XinjeConnectionError):
                raise
            except Exception as exc:
                self._close_locked()
                raise XinjeConnectionError(f"Lỗi truyền thông RTU: {exc}") from exc

    def read_coils(self, address: int, count: int) -> list[bool]:
        resp = self._transact(struct.pack(">BHH", 0x01, address, count))
        return _unpack_coils(resp[2:], count)

    def read_discrete_inputs(self, address: int, count: int) -> list[bool]:
        resp = self._transact(struct.pack(">BHH", 0x02, address, count))
        return _unpack_coils(resp[2:], count)

    def read_holding_registers(self, address: int, count: int) -> list[int]:
        resp = self._transact(struct.pack(">BHH", 0x03, address, count))
        return list(struct.unpack(f">{count}H", resp[2 : 2 + count * 2]))

    def write_coil(self, address: int, value: bool) -> None:
        val = 0xFF00 if value else 0x0000
        self._transact(struct.pack(">BHH", 0x05, address, val), expected_len=8)

    def write_register(self, address: int, value: int) -> None:
        self._transact(struct.pack(">BHH", 0x06, address, value & 0xFFFF), expected_len=8)

    def write_coils(self, address: int, values: Sequence[bool]) -> None:
        payload = _pack_coils(values)
        pdu = struct.pack(">BHHB", 0x0F, address, len(values), len(payload)) + payload
        self._transact(pdu, expected_len=8)

    def write_registers(self, address: int, values: Sequence[int]) -> None:
        count = len(values)
        payload = struct.pack(f">{count}H", *(v & 0xFFFF for v in values))
        pdu = struct.pack(">BHHB", 0x10, address, count, len(payload)) + payload
        self._transact(pdu, expected_len=8)
