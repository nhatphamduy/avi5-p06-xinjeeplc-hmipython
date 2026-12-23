"""Điểm khởi chạy chương trình điều khiển PLC Xinje XD5E-60 (AVI5 Cải Tiến).

Cách dùng:
    python main.py                        # Mở giao diện đồ họa (GUI)
    python main.py --sim                  # Mở GUI ở chế độ mô phỏng (không cần PLC thật)
    python main.py --cli --ip 192.168.6.6 # Chạy chế độ dòng lệnh (CLI)
    python main.py --cli --sim            # Chạy CLI ở chế độ mô phỏng
"""

from __future__ import annotations

import argparse
import sys
import threading
import time
import traceback

from controller import Avi5Controller
from plc_sim import LadderSimClient
from plc_map import (
    JOG_HEARTBEAT_S,
    DEFAULT_BAUDRATE,
    DEFAULT_MODBUS_PORT,
    DEFAULT_PARITY,
    DEFAULT_PLC_IP,
    DEFAULT_STOPBITS,
    DEFAULT_UNIT_ID,
)
from xinje_modbus import (
    XinjeModbusRTUClient,
    XinjeModbusTCPClient,
)


def _print_help() -> None:
    print(
        "\nLệnh điều khiển CLI:\n"
        "  t+ on | t+ off   : Jog trục Transfer + (M13)\n"
        "  t- on | t- off   : Jog trục Transfer - (M15)\n"
        "  c+ on | c+ off   : Jog trục Camera +   (M14)\n"
        "  c- on | c- off   : Jog trục Camera -   (M16)\n"
        "  stop             : Tắt tất cả bit Jog  (M13..M16 = OFF)\n"
        "  emg              : Dừng khẩn cấp       (M20 = ON)\n"
        "  unemg            : Xóa EMG mềm         (M20 = OFF)\n"
        "  start            : Chạy Auto           (M21 = ON)\n"
        "  reset            : Reset, giữ 6s để về gốc\n"
        "  reset off        : Tắt bit Reset       (M22 = OFF)\n"
        "  teach <pt>       : Teach điểm (t1|t2|t3|c1|c2 -> M60..M64)\n"
        "  goto <pt>        : Chạy tới điểm (t1|t2|t3|c1|c2 -> M70..M74)\n"
        "  status           : Đọc trạng thái máy, HSD0/HSD4, HD20..HD32, M10/M11\n"
        "  help             : Hiện hướng dẫn\n"
        "  q / quit         : Dừng Jog và thoát\n"
    )


def run_cli(args: argparse.Namespace) -> int:
    if args.sim:
        client = LadderSimClient(swap_words=args.swap_words)
        desc = "SIM (mô phỏng)"
    elif args.com:
        client = XinjeModbusRTUClient(
            port=args.com,
            baudrate=args.baud,
            parity=DEFAULT_PARITY,
            stopbits=DEFAULT_STOPBITS,
            unit_id=args.unit,
            swap_words=args.swap_words,
        )
        desc = f"RTU {args.com}@{args.baud}"
    else:
        client = XinjeModbusTCPClient(
            host=args.ip,
            port=args.port,
            unit_id=args.unit,
            swap_words=args.swap_words,
        )
        desc = f"TCP {args.ip}:{args.port} (unit={args.unit})"

    print(f"Đang kết nối PLC Xinje [{desc}]...")
    with Avi5Controller(client) as ctrl:
        print("Kết nối thành công!")
        _print_help()
        # Jog trên CLI giữ tới khi gõ lệnh off: cần gửi heartbeat nền cho watchdog của PLC
        jogging = threading.Event()
        closing = threading.Event()

        def _heartbeat() -> None:
            while not closing.wait(JOG_HEARTBEAT_S):
                if jogging.is_set():
                    try:
                        ctrl.jog_heartbeat()
                    except Exception as exc:
                        jogging.clear()
                        print(f"\nLỖI heartbeat jog (PLC sẽ tự dừng): {exc}")

        threading.Thread(target=_heartbeat, daemon=True).start()
        while True:
            try:
                cmd = input("AVI5> ").strip().lower()
            except (EOFError, KeyboardInterrupt):
                print()
                break
            if not cmd:
                continue
            if cmd.endswith(" on"):
                jogging.set()
            elif cmd.endswith(" off") or cmd in ("stop", "emg", "start", "reset") or cmd.startswith("goto "):
                jogging.clear()
            try:
                if cmd in ("q", "quit", "exit"):
                    break
                elif cmd == "help":
                    _print_help()
                elif cmd == "t+ on":
                    ctrl.jog_transfer_pos(True); print("OK: M13=ON")
                elif cmd == "t+ off":
                    ctrl.jog_transfer_pos(False); print("OK: M13=OFF")
                elif cmd == "t- on":
                    ctrl.jog_transfer_neg(True); print("OK: M15=ON")
                elif cmd == "t- off":
                    ctrl.jog_transfer_neg(False); print("OK: M15=OFF")
                elif cmd == "c+ on":
                    ctrl.jog_camera_pos(True); print("OK: M14=ON")
                elif cmd == "c+ off":
                    ctrl.jog_camera_pos(False); print("OK: M14=OFF")
                elif cmd == "c- on":
                    ctrl.jog_camera_neg(True); print("OK: M16=ON")
                elif cmd == "c- off":
                    ctrl.jog_camera_neg(False); print("OK: M16=OFF")
                elif cmd == "stop":
                    ctrl.stop_all_jog(); print("OK: M13..M16 = OFF")
                elif cmd == "emg":
                    ctrl.trigger_emg(); print("OK: EMG M20 = ON (đã tắt hết Jog)")
                elif cmd == "unemg":
                    ctrl.clear_emg_only(); print("OK: M20 = OFF")
                elif cmd == "start":
                    ctrl.press_start(); print("OK: START M21 = ON")
                elif cmd == "reset":
                    ctrl.press_reset()
                    print("Đang giữ Reset 6s để về gốc (Ctrl+C để hủy)...")
                    try:
                        for _ in range(30):
                            time.sleep(0.2)
                            ctrl.jog_heartbeat()
                    finally:
                        ctrl.release_reset()
                    print("OK: đã nhả Reset")
                elif cmd == "reset off":
                    ctrl.release_reset(); print("OK: M22 = OFF")
                elif cmd.startswith("teach "):
                    pt = cmd.split(maxsplit=1)[1]
                    ctrl.teach_point(pt); print(f"OK: Teach {pt}")
                elif cmd.startswith("goto "):
                    pt = cmd.split(maxsplit=1)[1]
                    ctrl.goto_point(pt); print(f"OK: Chạy tới {pt}")
                elif cmd == "status":
                    st = ctrl.read_status()
                    print(
                        f"  Transfer HSD0={st.transfer_pos} | Camera HSD4={st.camera_pos}\n"
                        f"  Teach: T1(HD20)={st.teach_t1} T2(HD22)={st.teach_t2} T3(HD24)={st.teach_t3} | "
                        f"C1(HD30)={st.teach_c1} C2(HD32)={st.teach_c2}\n"
                        f"  Auto Param: Speed(HD26)={st.transfer_auto_speed} Hz | Acc(HD28)={st.transfer_auto_acc} ms\n"
                        f"  Jog: M13(T+)={int(st.jog_transfer_pos)} M15(T-)={int(st.jog_transfer_neg)} "
                        f"M14(C+)={int(st.jog_camera_pos)} M16(C-)={int(st.jog_camera_neg)}\n"
                        f"  Ctrl: X20(EMG_HW_OK)={int(st.emg_hw_ok)} M20(EMG)={int(st.emg_m20)} "
                        f"M21(START)={int(st.start_m21)} M22(RESET)={int(st.reset_m22)} M1(HOME)={int(st.homing_m1)}\n"
                        f"  Vision: M0={int(st.vision_trigger_m0)} M10(Lan1)={int(st.vision_attempt1_m10)} "
                        f"M11(LOI)={int(st.vision_err_m11)} D110={st.vision_result}\n"
                        f"  Auto: D100={st.step_main} D200={st.step_line2} M201={int(st.line2_ready)}"
                    )
                else:
                    print("Lệnh không hợp lệ. Gõ 'help' để xem danh sách lệnh.")
            except Exception as exc:
                print(f"LỖI: {exc}")
    print("Đã dừng Jog và ngắt kết nối.")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Điều khiển PLC Xinje XD5E-60 - Máy AVI5")
    parser.add_argument("--cli", action="store_true", help="Chạy chế độ dòng lệnh thay vì GUI")
    parser.add_argument("--sim", action="store_true", help="Dùng PLC mô phỏng (không cần phần cứng)")
    parser.add_argument("--ip", default=DEFAULT_PLC_IP, help=f"IP PLC (mặc định {DEFAULT_PLC_IP})")
    parser.add_argument("--port", type=int, default=DEFAULT_MODBUS_PORT, help=f"Port Modbus TCP (mặc định {DEFAULT_MODBUS_PORT})")
    parser.add_argument("--com", default=None, help="Cổng COM nếu dùng Modbus RTU (VD: COM3)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUDRATE, help=f"Baudrate RTU (mặc định {DEFAULT_BAUDRATE})")
    parser.add_argument("--unit", type=int, default=DEFAULT_UNIT_ID, help=f"Station/Unit ID (mặc định {DEFAULT_UNIT_ID})")
    parser.add_argument("--swap-words", action="store_true", help="Đảo thứ tự word khi đọc/ghi 32-bit (HD/HSD)")
    args = parser.parse_args()

    if args.cli:
        return run_cli(args)

    from gui import run_gui

    run_gui(auto_sim=args.sim)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception:
        if sys.stderr is not None:
            raise
        # Chạy bằng pythonw (không có cửa sổ cmd): báo lỗi bằng hộp thoại
        from tkinter import Tk, messagebox

        Tk().withdraw()
        messagebox.showerror("Không mở được HMI", traceback.format_exc())
        sys.exit(1)
