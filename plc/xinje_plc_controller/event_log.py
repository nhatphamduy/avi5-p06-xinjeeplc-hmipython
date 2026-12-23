"""Log sản phẩm và log lỗi máy, ghi CSV (mở được bằng Excel) vào thư mục plc/logs.

Log được suy ra từ trạng thái HMI đọc được, nên chỉ có khi HMI đang mở và đã kết nối.
"""
from __future__ import annotations

import csv
from datetime import datetime
from pathlib import Path

LOG_DIR = Path(__file__).resolve().parent.parent / "logs"

PRODUCT_HEADER = ["Ngày", "Giờ vào", "Giờ ra", "Line", "Thời gian (s)", "Chụp lại", "Kết quả"]
ERROR_HEADER = ["Ngày", "Giờ", "Lỗi", "Bước D100", "Chi tiết"]

# Bước chờ xi lanh / vision: PLC không có timeout nên đứng quá lâu thì ghi log
STUCK_SECONDS = 20.0
STUCK_STEPS = {
    11: "chờ xi lanh về vị trí khi khởi tạo (X10, X13, X15)",
    21: "chờ xi lanh out và trục transfer tới vị trí nhận (X11, X13, X15)",
    25: "chờ kẹp ngắn kẹp (X12)",
    27: "chờ kẹp dài nhả (X15)",
    28: "chờ kẹp ngắn nhả (X13)",
    35: "chờ kết quả vision (D110)",
    36: "chờ xi lanh về vị trí trả hàng (X10, X13, X15)",
    45: "chờ xi lanh trước khi chạy băng (X10, X13, X15)",
}


class MachineLogger:
    def __init__(self, log_dir: Path = LOG_DIR, prefix: str = "") -> None:
        self.log_dir = Path(log_dir)
        self.prefix = prefix  # "mo_phong_" khi chạy mô phỏng, để không lẫn số liệu thật
        self.warning = ""  # khác rỗng khi chưa ghi được file
        self._pending: list[tuple[str, list[str], list]] = []
        self.reset()

    def reset(self) -> None:
        self._prev = None
        self._product: dict | None = None
        self._step_since: datetime | None = None
        self._stuck_logged = False

    # ------------------------------------------------------------------
    def update(self, st, now: datetime | None = None) -> None:
        now = now or datetime.now()
        prev, self._prev = self._prev, st
        step = st.step_main
        if prev is None:
            self._step_since = now
            if st.emg_active:
                self.error("Máy đang dừng khẩn lúc HMI kết nối", step, now=now)
        else:
            if step != prev.step_main:
                self._step_since, self._stuck_logged = now, False
            self._check_errors(prev, st, now)
        self._track_product(prev, st, now)
        self._flush_pending()

    def _check_errors(self, prev, st, now: datetime) -> None:
        step = prev.step_main  # khi dừng, PLC đã xóa D100 nên lấy bước ngay trước đó
        if prev.emg_hw_ok and not st.emg_hw_ok:
            self.error("Nhấn nút dừng khẩn (X20)", step, now=now)
        if st.vision_err_m11 and not prev.vision_err_m11:
            self.error("Lỗi camera", step, f"D110 = {st.vision_result}", now)
        elif st.emg_m20 and not prev.emg_m20 and st.emg_hw_ok:
            if not st.inputs.get("X27", True):
                self.error("Cảm biến an toàn bị che (X27)", step, now=now)
            else:
                self.error("Máy dừng (M20)", step, "nút DỪNG trên HMI, cảm biến an toàn hoặc mất về gốc", now)
        step = st.step_main
        if (not self._stuck_logged and step in STUCK_STEPS
                and (now - self._step_since).total_seconds() >= STUCK_SECONDS):
            self._stuck_logged = True
            self.error("Máy đứng chờ quá lâu", step, STUCK_STEPS[step], now)

    def _track_product(self, prev, st, now: datetime) -> None:
        step = st.step_main
        before = prev.step_main if prev else None
        product = self._product
        if product is None:
            if 23 <= step <= 47:  # hàng đã vào máy (X24)
                seen_entry = before is not None and 20 <= before <= 22
                self._product = product = {"in": now if seen_entry else None, "line": "", "retake": False}
            else:
                return
        if st.vision_result == 3:
            product["retake"] = True
        if 36 <= step <= 47 and st.vision_result in (1, 2):
            product["line"] = st.vision_result
        if before == 47 and 20 <= step < 30:
            self._close_product(now, "OK")
        elif step == 0:
            self._close_product(now, "Dừng giữa chừng")
        elif step < 20:  # khởi tạo lại: hàng cũ bị đẩy ra
            self._close_product(now, "Bị đẩy ra khi khởi tạo")

    def _close_product(self, now: datetime, result: str) -> None:
        product, self._product = self._product, None
        if product is None:
            return
        start = product["in"]
        done = result == "OK"
        self._append("san_pham", PRODUCT_HEADER, [
            f"{now:%Y-%m-%d}",
            f"{start:%H:%M:%S}" if start else "",
            f"{now:%H:%M:%S}" if done else "",
            product["line"],
            round((now - start).total_seconds(), 1) if start and done else "",
            "Có" if product["retake"] else "",
            result,
        ], now)

    def error(self, message: str, step: int = 0, detail: str = "", now: datetime | None = None) -> None:
        now = now or datetime.now()
        self._append("loi", ERROR_HEADER, [f"{now:%Y-%m-%d}", f"{now:%H:%M:%S}", message, step or "", detail], now)

    def stop(self, reason: str) -> None:
        """Gọi khi ngắt kết nối / đóng HMI: ghi nốt sản phẩm đang dở."""
        self._close_product(datetime.now(), reason)
        self.reset()
        self._flush_pending()

    # ------------------------------------------------------------------
    def _append(self, kind: str, header: list[str], row: list, now: datetime) -> None:
        self._pending.append((f"{self.prefix}{kind}_{now:%Y-%m-%d}.csv", header, row))
        self._flush_pending()

    def _flush_pending(self) -> None:
        """Excel đang mở file sẽ khóa ghi: giữ dòng lại và ghi ở lần sau."""
        while self._pending:
            name, header, row = self._pending[0]
            path = self.log_dir / name
            try:
                self.log_dir.mkdir(parents=True, exist_ok=True)
                new = not path.exists()
                with path.open("a", newline="", encoding="utf-8-sig" if new else "utf-8") as f:
                    writer = csv.writer(f)
                    if new:
                        writer.writerow(header)
                    writer.writerow(row)
            except OSError:
                self.warning = f"Chưa ghi được log {name} (đang mở bằng Excel?)"
                return
            self._pending.pop(0)
        self.warning = ""
