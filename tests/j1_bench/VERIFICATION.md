# Kết quả kiểm chứng J1

Cập nhật 2026-10-03. Phạm vi P0/P1 phần mềm; không phải chứng nhận phần cứng.

## Test host — đã chạy lại sau khi tiếp tục phiên

Lệnh: `./tests/j1_bench/test_host.sh` từ workspace, exit code 0.
C++17, `-Wall -Wextra -Werror -pedantic`, UBSan, dừng ngay khi có UB.

Kết quả: **8 nhóm test core + 1 nhóm adapter đều đạt**. Đây là chín nhóm
assertion, không phải số lượng chín tình huống độc lập hoặc 100% coverage.

- Codec: golden F5, signed int48/int32, checksum, noise/echo/concatenated frames.
- Parser: giới hạn chiều dài/token, số tràn, NUL/control bytes, CRLF.
- Gate: default không TX, read-only opcode allowlist, address/isolation/timing.
- Driver giả: vị trí khởi động khác target, động học hữu hạn và phản hồi trễ.
- Limit/E-stop/USB/mất bus/corrupt/deadline/async F5 rejection.
- Xác nhận dừng độc lập, ACK-only/late F5 không đủ, stop timeout khóa phục hồi.
- Fair polling với UART trễ, millis wrap, TX hết chỗ không kéo dài deadline.
- Regression: enable đang queued/pending gặp disarm/disconnect; envelope/delta,
  enabled check, invalidate dừng, stale-gap reset, deadline biên, reply sai địa chỉ.
- Adapter chạy chính `.ino`: default không Serial1, USB backpressure, bỏ RX khi
  reconnect, quota RX flood, STOP trước UI, đầu ra Monitor/Plotter.

## Compile Teensy — đã đạt trước lần gián đoạn gần nhất

Primary đã chạy đúng script với:

```bash
AR4_ARDUINO_CLI=/tmp/ar4-j1-toolchain/squashfs-root/resources/app/lib/backend/resources/arduino-cli \
AR4_ARDUINO_CONFIG=/tmp/ar4-j1-toolchain/arduino-cli.yaml \
./tests/j1_bench/build_teensy.sh
```

- Arduino CLI 1.5.1 trích từ Arduino IDE AppImage có sẵn.
- Teensy core 1.62.0, compiler package 15.2.1.
- FQBN `teensy:avr:teensy41:usb=serial`, exit code 0.
- FLASH code 50704, data 8136, headers 8740 bytes.
- RAM1 variables 10176, code 48152, padding 17384 bytes.
- RAM2 variables 12416 bytes.
- Có cảnh báo thiếu `/etc/udev/rules.d/00-teensy.rules`; không cài rule,
  không upload. Cảnh báo không ngăn compile.
- Artifact từng ở `/tmp/ar4-j1-build.sQZyWg`. Toolchain/artifact tạm đã mất
  sau khi tiếp tục phiên; không cung cấp link giả tới HEX còn tồn tại.
  Chạy script lại với toolchain sẵn có hoặc Verify bằng Arduino IDE.
- Lỗi compile ban đầu: namespace `j1` trùng hàm Bessel trong libc; sửa thành
  `ar4_j1`, sau đó compile thành công. Không sửa code sau lần compile cuối;
  phần hoàn tất sau gián đoạn là docs/memory và chạy lại host tests.

USB TX được đối chiếu source Teensy4 core 1.62: `usb_serial.c` có TX_SIZE=2048,
TX_NUM=4; availableForWrite trả dung lượng transfer trống, không chỉ kích thước
packet USB 64 byte. Buffer dòng Monitor tối đa 1023 byte vừa transfer này.
Khi thật sự nghẽn, sketch bỏ dòng và tăng counter; chưa đo throughput GUI thực.

## Review và nguồn thực thi

Root gọi trực tiếp `gpt-6-astra` High (`astra_j1_resume`) và `gpt-6.1-sol`
Medium (`sol61_j1_resume`). Sol viết code/test; Astra chỉ review; primary chạy
kiểm tra và hoàn tất tài liệu. Đây là model/effort được yêu cầu trong tool call,
không phải metadata model backend được xác minh độc lập.

Astra đã báo không còn blocker trong state/gate/stop và yêu cầu đối chiếu USB
buffer. Primary đã đối chiếu source core và trả bằng chứng. **Lượt xác nhận cuối
của Astra lỗi usage limit; không ghi là đã có final sign-off của Astra.**
Các lỗi review được sửa gồm 0x39 frame, completion, stale stop window, enable
cancel, polling starvation, NUL parser và late F5. Kết quả test độc lập ở trên
là bằng chứng phần mềm hiện có; review bổ sung có thể thực hiện khi model sẵn sàng.

## Đường biên chưa thử

Không mở cổng/đọc USB thật, upload, homing, enable hoặc điều khiển motor.
Chưa có firmware revision, capture, baud/address/mode xác minh, scale/sign/
gearing/zero, envelope, latency, stop vật lý hoặc kiểm chứng Plotter GUI.
Không thử mất điện/bus trên motor. P2/P3/P4 bench còn chưa thực hiện.
Firmware production vẫn inert; không thay ABI sáu trục hay chuyển backend thật.

## Hash nguồn tại bàn giao

```text
042e9f1056e3069a86c47610662ea84f9aa9cc57aab0546343a907b1f06e1681  ar4_j1_test/ar4_j1_test.ino
f0e8a172e2e6025c836551bf5b2e3eefeeaffa77695df00106ca12c69f44cbf7  ar4_j1_test/j1_config.hpp
8a45d1622e86bf9ab299a721c6241b48937a2740319715099dcde5b96474fd48  ar4_j1_test/j1_core.hpp
```

Đã kiểm tra hash production sketch/bridge/protocol không đổi so với đầu công việc.
