# Biên bản bench J1 — CHƯA THỰC HIỆN

Điền từ quan sát/capture thật; không lấy dữ liệu mock làm dữ liệu driver.

- Ngày/người thực hiện, mục tiêu, quyền upload/chạy đã thống nhất:
- Hash firmware/sketch/config, Teensy core/compiler:
- Servo42D hardware/firmware (Menu About), ảnh/nguồn đối chiếu:
- UART baud/8N1/address/native mode/UartRSP, bus chỉ J1 hoặc đối chiếu group:
- Transceiver/mức logic/A-B/GND/termination/nguồn:
- Motor rời hay gắn J1; tải/cơ khí/giới hạn; cơ chế dừng độc lập:
- LS26/E-stop39 kiểm tra trạng thái và polarity:
- Capture TX/RX read31/F1/3A/3E/39 (hex, timestamp, checksum):
- RTT min/p99/max, poll intervals, freshness và quarantine đã chọn:
- Encoder sign/scale/reset/gear ratio/zero (chưa biết ghi rõ):
- Vùng count/max_delta/RPM/acc/deadline/stop window/dwell/ngưỡng:
- Enable, finite F5 và stop capture; ACK/feedback/dừng đo thực:
- Độ trễ limit/E-stop/USB; mất bus có stop_confirmed=false:
- Plotter/Monitor thực tế, USB backpressure, reconnect không replay:
- Tiêu chí trước test, kết quả đo, đạt/không đạt, log đính kèm:
- Lỗi/tồn tại và điều kiện trước khi thử tiếp:

P2 chỉ đọc: chưa đạt. P3 chuyển động: chưa đạt. P4 fault bench: chưa đạt.
