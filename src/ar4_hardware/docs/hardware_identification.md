# Nhận diện MKS trước khi mở backend thật

Bạn chưa có manual hoặc firmware revision; chỉ biết model/version lúc mua.
Không cần tự tìm hoặc đoán packet. Đã tìm thấy nguồn Makerbase sau (2026-10-02):

- [Kho chính hãng SERVO42D/57D](https://github.com/makerbase-motor/MKS-SERVO42D-57D)
- [Các bản User Manual](https://github.com/makerbase-motor/MKS-SERVO42D-57D/tree/master/User%20Manual)

## Đối chiếu bổ sung: 28D/35D có trong manual chung

Đã tải và đọc bản RS485 V1.0.6 từ kho chính hãng. Nhận định trước rằng chưa tìm
được tài liệu áp dụng cho 28D/35D được thay bằng bằng chứng cụ thể dưới đây.
Dù tiêu đề chỉ ghi 42D/57D, manual có bảng tham số chung cho cả bốn model:

- Trang 33: chú thích rõ thứ tự 57D/42D/35D/28D trong bảng tham số truyền thông.
- Trang 9: dòng mặc định 28D 600 mA, 35D 800 mA, 42D 1600 mA,
  57D 3200 mA. Đây là giá trị mặc định trong manual, không phải cấu hình đã chọn
  cho motor trên robot; không copy dòng 42D sang 28D/35D.
- Trang 15: tọa độ encoder cộng dồn dùng 0x4000 đơn vị mỗi vòng motor.
  Dấu CW/CCW trong phần mô tả và ví dụ không nhất quán; phải xác minh dấu trên bench.
  Bench 2026-11-11 (J5, Dir=CW, chân DIR không nối): HmDir=CCW đi VỀ công tắc, nhưng F6 với bit 0x80
  (GUI ghi "Speed CCW") đi RA XA công tắc, encoder tăng → nhãn CW/CCW của F6 và HmDir ngược nhau. Backend không dùng
  nhãn này (dùng F5 tọa độ + đo chiều khi homing).
- Trang 49, mục 6.9: lệnh F5 điều khiển tọa độ tuyệt đối, cho phép cập nhật tốc độ
  và tọa độ khi lệnh trước đang chạy. Đây là cơ sở cho backend nhận setpoint từ PC,
  chưa phải chứng nhận bám được sáu trục ở 60 Hz.
- Trang 1: changelog V1.0.5 ghi sửa lỗi F4/F5 và bổ sung cập nhật dữ liệu F5 khi chạy.
- Trang 13: mục About hiển thị thông tin phiên bản. Khi có thể quan sát màn hình
  driver trong điều kiện hiện tại, đọc Menu → About, không chọn Cal/GoHome/Restore.

**Kết luận thiết kế:** có căn cứ dùng chung codec họ Servo D RS485 với cấu hình/
khả năng theo firmware và model. Chưa xác nhận mọi revision phần cứng chỉ khác
kích thước, cũng chưa xác nhận firmware thực tế trên sáu driver. Không dùng
README/changelog CAN thay cho RS485.

[Bản PDF đã lưu](vendor/mks_servo_d_rs485_v1.0.6.pdf),
[bản gốc Makerbase](https://github.com/makerbase-motor/MKS-SERVO42D-57D/blob/master/User%20Manual/V1.0.6/MKS%20SERVO42%2657D_RS485%20User%20Manual%20V1.0.6.pdf).

Phần tiếp theo vẫn cần đối chiếu driver thật; không yêu cầu người dùng tự tìm manual.

Khi thuận tiện, chỉ cần ghi lại nhãn/model/version trên driver hoặc link đơn hàng.
Ảnh rõ hai mặt bo mạch và chữ trên đầu nối giúp phân biệt revision phần cứng với
firmware. Không tháo hoặc cấp điện robot chỉ để cung cấp thông tin này. Firmware
revision có thể được ghi nhận từ màn hình đang có sẵn hoặc công cụ hãng sau khi
đã xác định đúng biến thể; chưa gửi lệnh dò protocol không rõ nguồn.

Sau khi đối chiếu đúng tài liệu, phiên bench riêng sẽ ghi lại:

1. Firmware thực tế, loại RS485, baud, địa chỉ từng driver, mode và cấu hình checksum.
2. Packet đọc encoder/trạng thái và phản hồi thật, gồm trường hợp lỗi/timeout.
3. Lệnh stop cùng bằng chứng driver xác nhận dừng; mất bus phải báo không xác nhận được.
4. Đơn vị encoder, dấu, zero, tỉ số truyền, giới hạn; đặc biệt bảng vít me–góc J5.
5. Tính chất cập nhật setpoint đang chạy: thay mục tiêu hay xếp hàng, độ trễ,
   giới hạn tần số, bám từng trục rồi mới phối hợp sáu trục.

Bus logic đã có cổng `Bus` để thay backend mô phỏng. Mở backend thật còn cần
codec đã đối chiếu packet, transport USB/RS485 vật lý, quy trình homing phía PC
và số đo bench. Phần này hiện bị khóa rõ ràng, không có byte/register tạm.

## Tool PC cấu hình 6 driver qua USB-RS485 (2026-11-10)

6 driver nối daisy-chain trên một bus RS485, địa chỉ 1..6 (J1..J6), baud 115200 (user xác nhận).
**Tháo Teensy khỏi bus RS485 trước khi dùng** (hai master sẽ đụng nhau).

- GUI: `python3 scripts/mks_tool.py` (xem trước không cần phần cứng: `--mock`). Một bảng tham số × 6 trục;
  vàng = đã sửa chưa ghi, xanh = driver trả status 1, đỏ = lỗi. Motion (F4/F5/F6, Enable, Set zero, GoHome,
  Calibrate, Restore) khóa tới khi tick ARM và xác nhận từng lệnh; STOP ALL gửi F7 tới từng địa chỉ và báo trục nào không xác nhận.
- Dòng lệnh: `python3 scripts/mks_rs485.py --port /dev/ttyUSB0 dump --save data/mks_config/before.json`.
- Self-check không phần cứng: `python3 scripts/test_mks_rs485.py`.
- 0x47 khớp manual V1.0.6. 0x48 trên driver thật dài 28 B (manual 27), lệnh 3B trả 2 byte — parser nhận cả hai (đo 2026-11-10, `data/mks_config/before_2026-11-10.json`).
- Không làm: MODBUS-RTU, long packet FC, ghi gộp 0x46, lệnh FD/FE (xung), 36 (ghi OUT), FF (lưu speed mode). Thông số 9D không đọc lại được (chỉ ghi).
