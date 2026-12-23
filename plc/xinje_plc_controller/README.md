# HMI Python cho PLC Xinje XD5E-60 (AVI5 Cải Tiến)

PLC chạy được không cần HMI. HMI dùng để jog, teaching, reset/start và theo dõi.

**Máy khác (Windows 64-bit, không cần cài gì):** copy nguyên thư mục `plc`, rồi bấm `chay_HMI.bat` (PLC thật) hoặc `chay_MO_PHONG.bat`. Python và thư viện nằm trong `plc/python`.

```powershell
..\python\python.exe -E -s main.py          # PLC thật, Modbus TCP 192.168.6.6:502
..\python\python.exe -E -s main.py --sim    # PLC mô phỏng chạy đúng ladder ../PLC1.xdp
..\python\python.exe -E -s test_controller.py
```

## File

| File | Vai trò |
| --- | --- |
| `../PLC1.xdp` | **Chương trình PLC duy nhất**, mở bằng XDPPro |
| `../_cu/` | Bản cũ để đối chiếu (không nạp vào máy) và `build_gon.py` (script đã sinh `PLC1.xdp`, chạy lại sẽ ghi đè) |
| `plc_sim.py` | PLC mô phỏng (đọc `.xdp`) + máy giả: xi lanh, băng tải, vision |
| `gui.py` / `main.py` | Giao diện Tkinter / dòng lệnh |
| `controller.py`, `plc_map.py`, `xinje_modbus.py` | Lệnh điều khiển, bản đồ địa chỉ, Modbus TCP/RTU |

## Log

HMI ghi vào `plc/logs/` (mỗi ngày một file CSV, mở bằng Excel):

- `san_pham_<ngày>.csv`: giờ vào, giờ ra, line, thời gian, có chụp lại không, kết quả.
- `loi_<ngày>.csv`: dừng khẩn, lỗi camera, cảm biến an toàn, đứng chờ quá 20s, mất kết nối.

Chỉ ghi khi HMI đang mở và kết nối; máy chạy lúc HMI tắt thì không có log. Chạy mô phỏng thì tên file có tiền tố `mo_phong_`.

## Chương trình PLC bản gọn

- `D100` chu trình chính: `1x` khởi tạo, `2x` nhận hàng, `3x` chụp ảnh, `4x` trả hàng, `0` = Manual/dừng.
- Nhận hàng (`D100` = 20-29): 3 xi lanh đều out (`Y11`, `Y13`, `Y15`) → hàng tới `X26`, băng quay thêm 1s rồi dừng → định vị: kẹp ngắn in, kẹp dài in 5s (cài được) rồi nhả → nhả kẹp ngắn, băng quay 1s → định vị lần 2 (`M7`), giữ kẹp ngắn → chụp ảnh.
- Thời gian (đơn vị 0.1s, chỉnh ở tab Chỉnh tay): `HD38` băng quay thêm sau `X26` (1s), `HD40` băng quay thêm lần 2 (1s), `HD42` kẹp dài (5s).
- Vị trí nhận hàng `HD20` mặc định 10 xung (teach đổi được). `X3` tạm bỏ qua: không còn phát hiện trục transfer trượt xung.
- Tốc độ/tăng tốc: transfer `HD26`/`HD28`, camera `HD34`/`HD36` (mặc định 10000 Hz, 300 ms); chỉnh ở tab Chỉnh tay.
- `D200` băng tải line 2. `M201` = line 2 đang chờ nhận hàng.
- Vision: `M0` trigger, `D110` = 1/2 trả line 1/2; 3 = chụp lại ở điểm 2; vẫn khác 1/2 → `M11` + `M20`.
- Teaching `M60..M64` → `HD20..HD32`; chạy tới điểm `M70..M74`.
- Jog `M13..M16` (`PLSF`), watchdog HMI `M65/M66`.

**Khác bản cũ:** bỏ lệnh cơ cấu qua `D0..D13` (ghi thẳng `Y`), bỏ `M100..M103`, `M200..M202`, `M12`, `M30` và các rung đã bị vô hiệu. Thiết bị nào khác đang ghi `D0..D13` hoặc đọc các bit này thì phải sửa theo.

## Về gốc (khi màn hình báo CHƯA VỀ GỐC)

1. Nhả nút dừng khẩn.
2. Đảm bảo không có người, vật trong vùng chuyển động; không còn hàng ở đầu vào/đầu ra băng tải (`X24`, `X25`).
3. **Nhấn giữ Reset đủ 5 giây** (trên HMI hoặc nút trên tủ). Nhả sớm thì không về gốc; HMI mất kết nối khi đang giữ thì PLC tự bỏ Reset sau 1 giây.

Hai xi lanh kẹp tự mở khi Reset; nếu cảm biến `X13`/`X15` không báo mở thì trục không chạy.

## Điều kiện an toàn trong PLC1.xdp

- **EMG `X20` đấu thường đóng:** mất tín hiệu là dừng trục (`STOP ... K1`), tắt mọi ngõ ra cơ cấu, chốt `M20` tới khi nhả nút **và** Reset.
- **Auto** chỉ Start được khi đã về gốc (`M31`) và đã teach đủ `HD22/24/30/32` (`M2`). Mất cờ về gốc khi đang Auto thì dừng.
- **Cảm biến an toàn `X27`:** chỉ bỏ qua khi băng tải đang đẩy hàng ra (bước 45-47, tối đa 15s). Băng dừng khi `X25` tắt và `X27` thông 2s liên tục. `X27` không còn khởi động băng line 2.
- **Reset** xóa lỗi ngay ở sườn lên; phải giữ đủ 5s hai trục mới về gốc (chỉ khi hai xi lanh kẹp đã mở).
- **Thao tác tay:** khóa khi Auto hoặc đang dừng khẩn. Jog cần HMI giữ `M65`. Lấy vị trí / chạy tới cần đã về gốc.

## Chưa được bảo vệ bằng phần mềm

- **Giới hạn hành trình `X1/X2/X6/X7`:** ladder không dùng; phải khai trong tham số xung và thử từng cái.
- Jog và "Chạy tới" không kiểm tra cảm biến an toàn. Băng tải bật tay từ HMI vẫn chạy nếu HMI mất kết nối.
- Không có tín hiệu lỗi servo đưa vào PLC. EMG cần cắt cứng nguồn động lực/khí, không chỉ dựa vào PLC.

## Trước khi chạy máy thật

PLC mô phỏng không thay cho XDPPro: `PLC1.xdp` đã compile không lỗi (23/12), **chưa nạp/thử trên máy**.

1. Nạp `PLC1.xdp` bằng XDPPro.
2. Tham số xung: chân chiều `Y0` = `Y4`, `Y1` = `Y5`; home/limit trục camera `X5`/`X6`/`X7`.
3. `X27` = cảm biến an toàn đầu ra (đã xác nhận). `X30` (cho phép trả line 1) cần đối chiếu đấu dây: không có trong bảng IO.
4. Jog từng trục, rồi chạy Auto không hàng, tay để ở EMG.
5. Chưa có timeout khi vision không trả `D110`.
