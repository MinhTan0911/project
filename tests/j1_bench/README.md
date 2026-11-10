# Test riêng J1 — Teensy 4.1 / MKS Servo42D

Bộ test thực hiện phần **P0/P1 (code, mô phỏng, compile)** của
[plan J1](../../firmware/J1_TEST_PLAN.md). Chưa thử driver thật, chưa upload,
homing hoặc chạy motor. Firmware sáu trục giữ nguyên.

**Mặc định không khởi động Serial1 và không phát byte RS485.** Có thể Verify
sketch và dùng console USB sau một lần upload được cho phép; để đọc driver phải
điền cấu hình đã đối chiếu phần cứng. Lệnh console không mở khóa cấu hình.

## Folder

| File | Chức năng |
|---|---|
| [ar4_j1_test/ar4_j1_test.ino](ar4_j1_test/ar4_j1_test.ino) | Sketch Arduino, GPIO, USB/RS485 không chặn, Monitor/Plotter |
| [ar4_j1_test/j1_config.hpp](ar4_j1_test/j1_config.hpp) | Cấu hình bench duy nhất cần điền từ phần cứng thật |
| [ar4_j1_test/j1_core.hpp](ar4_j1_test/j1_core.hpp) | Codec, parser, scheduler, quyền chạy và giám sát lỗi |
| [host/test_j1.cpp](host/test_j1.cpp) | Clock/UART/driver giả có động học và trễ phản hồi |
| [host/test_adapter.cpp](host/test_adapter.cpp) | Test trực tiếp sketch với Arduino API giả |
| [test_host.sh](test_host.sh), [build_teensy.sh](build_teensy.sh) | Test host / compile-only |
| [VERIFICATION.md](VERIFICATION.md) | Kết quả thực tế và giới hạn |
| [evidence/BENCH_TEMPLATE.md](evidence/BENCH_TEMPLATE.md) | Mẫu ghi nhận bench, chưa có số đo thật |

## Chạy test và Verify

```bash
cd /home/tan/f_project/tests/j1_bench
./test_host.sh
# Arduino CLI đã có trên PATH và Teensy core đã cài:
./build_teensy.sh
```

`test_host.sh` cần g++ C++17, dùng warnings-as-errors và UBSan, không dùng ROS
hoặc thiết bị. Có thể đặt `CXX=clang++` nếu đã cài compiler tương ứng.
`build_teensy.sh` nhận `AR4_ARDUINO_CLI` (đường dẫn executable) và
`AR4_ARDUINO_CONFIG` (file YAML tùy chọn), compile `teensy:avr:teensy41:usb=serial`.
Script in đường dẫn artifact tạm; không tìm port, upload hoặc đổi cấu hình IDE.
Các toolchain/artifact `/tmp` của phiên trước có thể mất khi phiên kết thúc.

Trong Arduino IDE:

1. Cài Teensy qua Boards Manager theo [hướng dẫn firmware](../../firmware/README.md).
2. Mở **ar4_j1_test/ar4_j1_test.ino** trong folder này; các header ở cùng sketch,
   không cần import thư viện Ar4Bridge của firmware sáu trục.
3. Chọn **Teensy 4.1**, **USB Type: Serial**, nhấn **Verify**.
4. Chỉ Upload khi đã chuẩn bị và cho phép bench riêng. Mở Serial Monitor, chọn
   newline (LF hoặc CRLF), chờ USB kết nối rồi gửi `info`, `status`, `help`.
   Dữ liệu đang nằm trong USB lúc reconnect bị bỏ để tránh phát lại lệnh cũ.

USB Serial 115200 là giá trị giao diện, không phải baud RS485.

## Cấu hình phần cứng — không chép giá trị mock lên motor

J1: Nema17 + Servo42D. UART **Serial1 RX=0, TX=1** tới transceiver tự chuyển
chiều; không có DE/RE. Xác minh logic 3.3 V, chiều tín hiệu, A/B, nguồn, GND,
termination/bias thực. LS26 INPUT_PULLDOWN/HIGH-active, E-stop39
INPUT_PULLUP/LOW-active. Giữ dây LS COM→GPIO, NC→GND, NO→3.3 V; không phát hiện
đứt dây. Đầu vào E-stop phần mềm không thay thế cơ chế dừng độc lập khi mất bus.

Điền các trường trong `bench_config()`; mọi giá trị hiện bằng 0/false/unknown
là **khóa chủ động**, không phải giá trị mặc định sử dụng trên driver.

| Nhóm | Trường / bằng chứng cần có |
|---|---|
| Đọc | `isolated_bus_verified`, `read_verified`, `address`, `baud`, `firmware`; xác nhận model/firmware, native FA/FB, 8N1, phản hồi bật, và địa chỉ đúng J1 |
| Timing đọc | `reply_ms`, `fresh_ms`, `encoder_poll_ms`, `status_poll_ms`, `quarantine_ms`; dùng budget ban đầu có căn cứ rồi đo/điều chỉnh ở bench chỉ đọc |
| Chạy | `motion_verified`, `mechanics_verified`, `f5_verified`, `stop_verified`; chỉ bật sau bench đọc, capture và kiểm tra cơ khí/dừng độc lập |
| Vùng chạy | `minimum`, `maximum` (absolute motor count), `max_delta_counts` (độ dịch chuyển tối đa mỗi lệnh), `max_speed` (RPM motor), `max_acc`, `stop_acc` (mã acc của driver) |
| Giám sát | `max_move_ms`, `stop_ms`, `dwell_ms`, `stable_counts`, `tracking_error_units`, `tracking_dwell_ms`; ngưỡng phải phù hợp giới hạn bench |
| Nhả torque | `disable_safe`; chỉ bật khi cơ khí cho phép mất lực giữ |

Các trường thời gian dùng ms, phải nhỏ hơn nửa chu kỳ uint32. `Config::motion()`
kiểm tra thêm quan hệ timing; `info` báo `read_gate`/`motion_gate`. Gate false
nghĩa cấu hình chưa đủ điều kiện, không nên bỏ check để chạy.
Địa chỉ group dùng chung dải số với unicast: `address>0` chỉ loại broadcast;
phải kiểm chứng bus chỉ có J1 hoặc không có trùng group/unicast trên bus.

Đọc Menu→About/settings để đối chiếu manual trước bật đọc. Bench chỉ đọc dùng
để thu capture xác nhận; **không bật motion chỉ dựa vào việc khai báo boolean**.
Không tự calibration, homing, reset encoder, ghi EEPROM hoặc đổi mode/địa chỉ.

## Console và monitor

| Lệnh | Hành vi |
|---|---|
| `help`, `info`, `status` | Cú pháp, capability/config, snapshot |
| `poll on`, `poll off` | Bật/tắt xuất telemetry; polling an toàn nội bộ vẫn chạy |
| `format monitor`, `format plotter` | Chỉ đổi lúc ReadOnly/Disarmed; Plotter chỉ xuất các cặp số `label:value` |
| `enable` | Cấp torque khi motion gate và feedback đủ điều kiện; sau ACK phải qua xác nhận dừng |
| `arm` | Trả token dùng một lần, hết hạn sau 5 giây |
| `move_counts TOKEN TARGET RPM ACC MAX_MS` | Một mục tiêu tuyệt đối hữu hạn; thay các từ viết hoa bằng số đã tính/duyệt cho bench |
| `stop`, `disarm` | Hủy quyền chạy/lệnh đang chờ và yêu cầu dừng khi motion profile được mở |
| `disable` | Chỉ sau xác nhận dừng, feedback mới và `disable_safe` |
| `clear_fault` | Chỉ xóa latch cục bộ khi nguyên nhân hết và dừng đã xác nhận; không tự arm hoặc clear bảo vệ driver |

Không có queue chuyển động, tốc độ vô hạn hoặc raw packet passthrough. Lệnh bị
lỗi/thiếu token không chạy. ACK console là chấp nhận nội bộ, không phải motor
hoàn tất; F5 ACK là hint, không phải bằng chứng dừng. `stop` ở ReadOnly không
phát lệnh driver — không dùng firmware ReadOnly làm nút dừng motor.

Monitor hiển thị target/measured count, delta tới mục tiêu, tuổi/validity mẫu,
vận tốc suy từ encoder (count/s), trạng thái driver, sai lệch nội bộ driver,
limit/E-stop, fault, thời hạn và các bộ đếm lỗi/drop. `error_count` là khoảng
cách tới đích cuối, **không phải following error của profile nội bộ MKS**;
`shaft_error_51200` từ 0x39 có thang riêng 51200/vòng.
Plotter v1 gồm target/measured/delta/valid/fault/stop_confirmed; vận tốc xem
trong Monitor. Không xen log text trong Plotter. USB nghẽn thì telemetry bị bỏ
và tăng `log_drop`; bus và giám sát tiếp tục chạy.

Chỉ một ứng dụng mở port tại một thời điểm. Chuyển Monitor↔Plotter khi disarmed;
đổi công cụ có thể ngắt USB. Không arm rồi chuyển công cụ. Nếu Plotter của IDE
không có input lệnh phù hợp, chỉ dùng Plotter cho quan sát read-only và Monitor
cho vận hành. GUI thực chưa được nghiệm thu.

Timestamp là thời điểm Teensy nhận xong reply, không phải timestamp encoder từ
MKS. Encoder signed int48, F5 target signed int32. Chỉ khi xác minh scale/dấu:
`q_J1 = sign * (count-zero) * 2*pi/(16384*gear_ratio)`; chưa có calibration nên
không cung cấp move_deg hoặc báo vị trí khớp đã hiệu chuẩn.

## Dừng, timeout và khả năng còn chưa xác minh

Serial Monitor không tự phát heartbeat. Mỗi move có deadline cục bộ; nếu app
PC treo nhưng USB vẫn hiện diện, move có thể tiếp tục tới mục tiêu hoặc deadline.
Mất USB được phát hiện thì hủy lệnh/token và yêu cầu dừng khi bus còn hoạt động.
Reconnect/reset không tự chạy lại. Sampling streaming từ PC là phần mở rộng,
chưa thuộc bộ test này.

Dừng được xác nhận bằng F1 stopped mới và nhiều mẫu encoder ổn định trong
`dwell_ms`; ACK-only không đủ. Mất bus/stale/stop timeout giữ dừng chưa xác nhận.
Stop timeout chốt lỗi, không thể tự clear chỉ vì phản hồi tới trễ; cần phục hồi
có kiểm soát khi đã bảo đảm motor dừng độc lập. Không tự tắt torque khi lỗi.

Firmware chỉ giám sát khi Teensy còn hoạt động; không bảo đảm dừng khi mất điện,
không giải quyết phanh/chống tụt, không chứng minh góc đầu ra cơ khí từ encoder
motor. Thử phần cứng tiếp theo: đọc trạng thái trước, rồi mới enable/move nhỏ và
fault test có chuẩn bị; ghi vào mẫu evidence. Không lấy pass mock làm pass bench.

## Nguồn giao thức

[Manual Makerbase RS485 V1.0.6](../../src/ar4_hardware/docs/vendor/mks_servo_d_rs485_v1.0.6.pdf)
và [provenance/hash](../../src/ar4_hardware/docs/vendor/SOURCE.md): p14 framing/checksum,
p15 encoder31, p17 error39/enable3A/protection3E, p38 F1/F3, pp49–50 F5/stop.
Không dùng lệnh tốc độ32 vì bảng reply mâu thuẫn; không triển khai F7 trong v1.
Đây là codec theo tài liệu; phiên bản firmware thực vẫn cần xác minh.
