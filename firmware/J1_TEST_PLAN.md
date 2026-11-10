# Kế hoạch test J1 bằng Arduino IDE — Teensy 4.1 + MKS Servo42D

Ngày lập: 2026-10-02. **P0/P1 đã có code/test và compile thành công; P2–P4 bench chưa thực hiện.**

Bàn giao: [README test J1](../tests/j1_bench/README.md),
[kết quả kiểm chứng](../tests/j1_bench/VERIFICATION.md).
Review Astra đã xử lý các blocker; lượt xác nhận cuối bị usage limit, ghi rõ
trong verification. Không upload hoặc chạy motor.

Theo yêu cầu mới, gom sketch, tests, scripts và evidence vào một folder riêng:
`../tests/j1_bench/`. Các đường dẫn dự kiến ở bảng phase dưới đây là thiết kế
ban đầu; đường dẫn bàn giao thực tế được ghi trong README của folder test.

Mục tiêu là một sketch bench riêng cho J1 Nema17: đọc phản hồi thật, kiểm tra
RS485, chạy một chuyển động hữu hạn khi đủ điều kiện, quan sát và thử xử lý lỗi.
Không cần ROS/MoveIt hoặc IK cho bài test này. PC vẫn sở hữu IK/FK, quỹ đạo và
chuyển đổi đơn vị trong kiến trúc robot; Teensy chỉ nhận lệnh motor, giao tiếp và
giám sát cục bộ; driver MKS thực hiện vòng điều khiển và ramp nội bộ của nó.

## 1. Căn cứ và quyết định kiến trúc

Đã đối chiếu [sketch hiện tại](ar4_mks_bridge/ar4_mks_bridge.ino),
[Bridge](../src/ar4_hardware/include/ar4_hardware/bridge.hpp),
[USB protocol](../src/ar4_hardware/include/ar4_hardware/protocol.hpp) và
[nhận diện phần cứng](../src/ar4_hardware/docs/hardware_identification.md).

- Sketch production dùng USB binary 128 byte/CRC32, không nhận lệnh text.
  `Bridge` yêu cầu đủ sáu encoder hợp lệ, `homed`, deadline tối đa 100 ms và
  freshness lệnh 150 ms. Không thể thay thành test J1 bằng cách giả năm encoder
  còn lại hoặc đặt `mock_homed=true` trên phần cứng.
- Tạo sketch `firmware/ar4_j1_test/ar4_j1_test.ino` độc lập, giao thức USB text
  riêng. Tái sử dụng nguyên tắc bộ đệm hữu hạn, timestamp, fault latch và TX
  không chặn; không sửa ABI sáu trục để phục vụ bài bench.
- `ar4_mks_bridge` và `UnverifiedBus` tiếp tục inert. Test J1 thành công chưa
  tự động mở backend robot hoặc chứng minh chạy sáu trục được ở 60 Hz.
- Có đủ manual hãng để thiết kế/test codec offline. Tách rõ
  `spec_backed` (đúng tài liệu) với `bench_verified` (đã đối chiếu driver thật).
  Không đợi người dùng tự tìm lại manual; firmware thực tế là đầu vào của gate bench.

## 2. Phạm vi phần cứng và các đầu vào chưa xác minh

| Hạng mục | Kế hoạch / điều kiện trước gate tương ứng |
|---|---|
| USB | `Serial`, USB Type Serial, Serial Monitor/Plotter là một chủ cổng tại một thời điểm |
| RS485 | `Serial1`, RX=0, TX=1; transceiver tự chuyển chiều, không thêm DE/RE giả định |
| Điện | Đối chiếu module 3.3 V, TX/RX, GND tham chiếu, A/B, nguồn driver và termination/bias theo bus thực; không nối trực tiếp UART vào A/B |
| Driver | J1 Servo42D; ghi Menu→About, baud, địa chỉ, mode, trạng thái UartRSP và lựa chọn native/Modbus; không tự Cal/GoHome/Restore |
| Địa chỉ | Một địa chỉ J1 đã xác nhận; chặn 0/broadcast, group và lệnh multi-motor; ưu tiên bus bench chỉ có J1 |
| LS J1 | Pin 26, `INPUT_PULLDOWN`, HIGH=chạm; giữ COM→GPIO, NC→GND, NO→3.3 V như workspace; không coi đây là phát hiện đứt dây |
| E-stop | Pin 39, `INPUT_PULLUP`, LOW-active; phải thử mức logic thực, không tự đổi polarity |
| Cơ khí | Ghi motor rời hay đã gắn J1, tải, vùng chạy cho phép, dấu, gearing, zero, giới hạn tốc độ/gia tốc/hành trình |

Read-only firmware không có nghĩa cấp điện driver chắc chắn không gây chuyển động:
cần kiểm tra cấu hình chạy/homing khi bật nguồn và điều kiện giữ cơ khí trước bench.
Pin 39 là đầu vào phần mềm; mất Teensy/bus không bảo đảm gửi được stop. Cơ chế
dừng độc lập RS485 phải được xác nhận trước thử lỗi mất bus có chuyển động.
Các đầu vào còn thiếu không chặn codec, mock hoặc compile-only.

## 3. Codec và tập lệnh MKS tối thiểu

Nguồn: [manual RS485 V1.0.6 đã lưu](../src/ar4_hardware/docs/vendor/mks_servo_d_rs485_v1.0.6.pdf),
[nguồn/SHA-256](../src/ar4_hardware/docs/vendor/SOURCE.md). Số trang dưới đây là
số in trong manual. Chọn native FA/FB khi đã xác nhận driver ở chế độ tương ứng;
không trộn native checksum với Modbus CRC16 hoặc USB CRC32 của project.

| Chức năng | Căn cứ và xử lý |
|---|---|
| Frame | Trang 14: FA request, FB response, address/function/data; checksum là tổng byte modulo 256 dù bảng gọi CRC |
| Encoder | `0x31`, trang 15: signed int48, 0x4000 count/vòng motor; giải mã dấu/byte order và test biên |
| Enable/protection | Đọc `0x3A`, `0x3E`, trang 17; trạng thái driver `0xF1`, trang 38; không phát minh thanh ghi fault tổng quát |
| Sai lệch driver | `0x39`, trang 17: thang 51200/vòng, khác thang encoder; hiển thị tên/đơn vị riêng |
| Enable | `0xF3`, trang 38; chỉ ở gate motion, ACK không chứng minh motor đứng yên |
| Chuyển động hữu hạn | `0xF5`, trang 49: absolute signed int32 axis, speed/acc của driver; chặn mục tiêu ngoài int32 và vùng bench |
| Dừng | Dừng giảm tốc F5 theo trang 50; emergency F7 trang 39 chỉ khi đã xác nhận firmware/ứng xử phù hợp |

Manual có mâu thuẫn dấu CW/CCW ở trang 15 và bảng reply của lệnh tốc độ `0x32`
trang 16 ghi function `0x31`. Không tự sửa mơ hồ thành dữ kiện đã chứng minh.
Ban đầu suy ra vận tốc từ các mẫu encoder mới có timestamp; chỉ mở đọc RPM
trực tiếp khi có capture xác nhận. F5 update khi chạy là capability cần kiểm tra
riêng nếu làm streaming sau này (changelog trang 1, mô tả trang 49).

Một transaction solicited đang chờ tại một thời điểm; phân biệt phản hồi đọc,
ACK bắt đầu, thông báo hoàn thành và reply trễ. MKS không có session/sequence
như USB project. Sau timeout không gửi lại chuyển động tự động; chốt lỗi, dừng,
đọc lại trạng thái và làm sạch phiên giao dịch theo thời gian đã đo. Không được
để F5 completion cũ hoàn tất thao tác mới. STOP có ưu tiên hủy lệnh chờ; phải
kiểm tra cả trạng thái dừng mới và encoder, không dựa riêng reply F5 cùng opcode.

## 4. Serial Monitor: giao diện đề xuất

USB text kết thúc bằng LF, chấp nhận CRLF; buffer cố định 128 byte, tối đa một
lệnh hữu hạn đang thực hiện, không có queue chạy nối tiếp. Parser từ chối dòng
quá dài, token dư, số tràn/NaN, lệnh không biết; không làm thay đổi trạng thái
chạy khi gặp input lỗi. Đây là giao diện sẽ xây, **chưa có trong sketch hiện tại**.

| Lệnh | Hành vi |
|---|---|
| `help`, `info`, `status` | Trả capability, cấu hình và trạng thái; info có firmware thực hoặc `unknown`, không suy từ bản manual |
| `poll on`, `poll off` | Bật/tắt in định kỳ; `off` không tắt polling an toàn nội bộ |
| `format monitor`, `format plotter` | Đổi format khi DISARMED; không đổi cổng hoặc ngắt giám sát |
| `arm` | Cấp token dùng một lần, hết hạn sau 5 s; chỉ sau gate motion, phản hồi mới và không lỗi/input kích hoạt |
| `move_counts <token> <absolute_count> <speed_rpm> <acc_code> <max_ms>` | Một mục tiêu motor tuyệt đối, trong envelope đã duyệt; tiêu thụ token; hết thời hạn thì stop và latch lỗi |
| `stop` | Luôn được tiếp nhận kể cả không arm; hủy token/lệnh chờ và yêu cầu dừng, không tự disable |
| `disarm` | Hủy quyền phát lệnh; nếu đang chạy phải đi qua STOPPING, không báo đã dừng ngay |
| `enable`, `disable` | Enable cần motion capability đã xác minh, envelope và gate cơ khí dù chưa arm, vì cấp torque có thể làm motor dịch chuyển; disable yêu cầu đã dừng và cơ khí cho phép nhả torque |
| `clear_fault` | Chỉ xóa latch cục bộ khi nguyên nhân hết, phản hồi mới, dừng xác nhận; không clear bảo vệ driver hoặc re-arm tự động |

Không cung cấp raw hex passthrough, đổi baud/address, ghi EEPROM, zero encoder,
homing, calibration driver hoặc lệnh tốc độ vô hạn trong phiên bản đầu.
Không chấp nhận `move_deg` vì chưa có calibration J1.

**Heartbeat:** người dùng không thể gõ lệnh mỗi 100 ms để thỏa Bridge hiện tại.
Chế độ Monitor vì vậy dùng một lệnh hữu hạn, deadline cục bộ và envelope chặt,
không yêu cầu heartbeat bàn phím, không dùng hoạt động in telemetry làm heartbeat.
USB disconnect được phát hiện thì yêu cầu stop ngay; USB còn kết nối không chứng
minh PC/app còn sống. Nếu app treo mà kết nối vẫn hiện diện, lệnh chỉ có thể tiếp
tục đến mục tiêu hoặc `max_ms`. Hành vi này phải được chấp nhận tại gate motion;
nếu yêu cầu dừng ngay khi app mất heartbeat, dùng host script tự động.

Host streaming là phase tùy chọn sau bài J1, không thuộc deliverable v1: host
sở hữu sampling/conversion, gửi session/sequence/deadline/heartbeat, Teensy giám
sát timeout độc lập. Không mở Plotter/Monitor tranh cổng với script; host có thể
ghi CSV/đồ thị riêng. Không nới watchdog sáu trục để tiện gõ tay.

## 5. Phản hồi, Plotter và đơn vị

Monitor định kỳ 5–10 Hz: thời gian, state, command ID cục bộ, target_count,
measured_count (raw int48), target_minus_measured_count, measured_age_ms/valid,
driver_status, protection, LS26, E-stop39,
deadline_remaining, stop_requested/stop_ack/stop_confirmed, CRC/timeouts và log_drop.
Mẫu mới chỉ được cập nhật sau frame hợp lệ đúng address/function/length/checksum.
Timestamp là lúc nhận phản hồi hoàn chỉnh; ghi rõ không phải timestamp acquisition
do driver cấp. Dùng RTT và budget polling làm biên sai số tuổi mẫu.

Plotter xuất một dòng các trường `label:value`, cách bằng tab, kết thúc LF;
không xen text debug hoặc ACK vào luồng số. Dùng target và measured cùng đơn vị
motor count; profile phụ riêng cho vận tốc hoặc trạng thái để tránh khác thang
làm đồ thị khó đọc. Kèm `valid`, `fault`, `stop_confirmed`; dữ liệu cũ có valid=0,
không biến target thành measurement. Buffer sự kiện để xem lại bằng Monitor.
Đổi công cụ hiển thị chỉ khi DISARMED; disconnect/reconnect vô hiệu token và
không tự chạy lại. Trước khi ARM trong Plotter, xác nhận phiên bản IDE có đường
gửi lệnh hoặc dùng một frontend host duy nhất; không dựa vào hai app cùng cổng.
Format được nghiệm thu trên IDE thực theo
[hướng dẫn Serial Plotter Arduino](https://docs.arduino.cc/software/ide-v2/tutorials/ide-v2-serial-plotter/).

Với encoder count c, độ motor là `360*c/16384`; số tuyệt đối nhiều vòng giữ bằng
int64, không ép sớm thành float/int32. Vận tốc suy ra từ hai mẫu mới và dt>0;
invalid sau mất mẫu/reset/gap quá lớn. Khi đã xác nhận C=16384, dấu s, zero c0 và
G vòng motor/vòng J1: `q_J1 = s*(c-c0)*2*pi/(C*G)` rad. PC chuyển đổi và tạo
target_count; Teensy kiểm tra envelope motor. Offset chỉ để hiển thị không phải
homing. Encoder trục motor cũng không chứng minh vị trí đầu ra qua hộp số/backlash.

## 6. Scheduler và máy trạng thái

Các state: `BOOT → READ_ONLY → DISARMED → ARMED → MOVING → STOPPING → DISARMED`,
bất kỳ lỗi nào chốt `FAULT`; thông tin stop vẫn được theo dõi trong FAULT.
READ_ONLY không phát enable/move/stop hoặc ghi cấu hình. Chuyển sang motion
build/profile cần qua các gate dưới; không có token console vượt khóa build.

Loop cooperative, không `delay`, chờ serial, `readString`, `flush` chặn hoặc retry
vô hạn. Mỗi vòng lấy GPIO trước, xử lý deadline/fault và cấp ưu tiên STOP, rồi
RX/TX với quota byte, transaction timeout, polling và telemetry theo budget.
Đích thiết kế ban đầu: kiểm tra input/deadline mỗi ≤1 ms, encoder 50 Hz,
status/protection 10 Hz, USB hiển thị 10 Hz. Đây là chỉ tiêu cần đo, chưa là
latency chứng nhận; giảm poll theo baud và RTT thực, không giảm ưu tiên an toàn.

Tính tải UART bằng byte request+reply, framing thực, turnaround và khoảng chờ.
Manual trang 14 yêu cầu request liên tục: chuẩn bị toàn frame rồi chỉ enqueue
khi TX có đủ chỗ; không chia byte qua nhiều vòng loop gây khe dài. Không để USB
backpressure chặn bus/safety; bỏ telemetry cũ với bộ đếm, giữ latch sự kiện.
Timer dùng phép trừ unsigned và có test wrap. READ_ONLY và motion có tập opcode
allowlist riêng; mọi đường TX đều kiểm tra đúng địa chỉ J1.

Chọn T_reply, T_fresh, T_stop và max_ms theo capture p99/max + margin cùng giới
hạn cơ khí; mock dùng thời gian xác định riêng. Chỉ mở motion khi mọi tham số
bắt buộc đã có giá trị và kiểm tra quan hệ. Budget dừng gồm poll/input, truyền,
driver deceleration và độ trễ cơ khí, không chỉ thời gian loop.

## 7. Ma trận lỗi và xác nhận dừng

| Sự kiện | Phản ứng và điều kiện phục hồi |
|---|---|
| LS26 hoặc E-stop39 active | Chốt lỗi ngay trên cạnh active; không debounce trì hoãn trip; yêu cầu stop đã xác minh; nhả input không tự chạy lại |
| USB disconnect/reboot | Hủy token/lệnh; đang chạy thì stop nếu Teensy/bus còn hoạt động; reset không replay; thời hạn cục bộ xử lý host treo trong Monitor |
| RS485 timeout/mất bus | Invalidate measurement, chốt lỗi, yêu cầu stop có giới hạn; báo `stop_confirmed=false`; dùng cơ chế dừng độc lập, không tuyên bố firmware đã dừng motor |
| Bad checksum/address/length | Bỏ frame, tăng counter; không refresh age; lỗi kéo dài đến freshness deadline thì trip |
| Driver reject/protection | Hủy motion, stop/latch; không tự gửi lệnh clear protection |
| Sai lệch quá ngưỡng hoặc quá max_ms | Stop/latch; ngưỡng và thời gian duy trì phải được cấu hình cho bench, không lấy số synthetic mock |
| USB TX đầy | Drop telemetry có đếm; polling và input vẫn đúng budget |

`stop_requested`, `stop_ack` và `stop_confirmed` là ba trường độc lập. ACK/started
chỉ chứng minh driver nhận/xử lý lệnh. Xác nhận dừng cần trạng thái stopped mới
cộng chuỗi mẫu encoder mới ổn định trong cửa sổ với ngưỡng đã chọn; một mẫu đứng
yên hoặc target==measured không đủ. Dừng do LS vẫn là fault, không phải move success.
Nếu quá T_stop hoặc không còn feedback, giữ trạng thái unconfirmed và quyền chạy
bị khóa. Mất điện Teensy không chạy được watchdog phần mềm; không hứa xử lý được
bằng RS485. Không tự homing/rút khỏi limit trong bản v1.

## 8. Deliverable và thứ tự triển khai sau khi yêu cầu viết code

| Phase | File/deliverable dự kiến | Acceptance gate |
|---|---|---|
| P0 — codec/offline | `firmware/ar4_j1_test/` gồm sketch, config, codec, parser, supervisor; test host dưới `firmware/tests/j1/` | Read-only là mặc định; golden packets có nguồn trang; không I/O phần cứng |
| P1 — Arduino compile | `scripts/build_ar4_j1_test.sh`, README J1; dùng CLI sẵn trong IDE | Compile Teensy 4.1 USB Serial; script không upload/discover port; Verify được trong IDE; production bridge giữ inert |
| P2 — bench chỉ đọc | Capture/config/evidence J1 dưới `firmware/evidence/j1/` | Chỉ sau cho phép flash/bench: xác nhận firmware/baud/address/mode, encoder/status, GPIO, RTT, parser; TX allowlist chứng minh không có lệnh ghi |
| P3 — enable và move hữu hạn | Motion profile J1 + hướng dẫn vận hành | Chỉ sau cấp phép chuyển động riêng: cơ khí/envelope/dừng độc lập đủ điều kiện; enable không nhảy; một mục tiêu nhỏ, tốc độ giới hạn; kiểm chứng dấu/scale/stop |
| P4 — lỗi có kiểm soát | Báo cáo timing/fault/Plotter; bảng capability đã xác minh | Fault injection offline trước; thử lỗi bench theo điều kiện dừng độc lập; reconnect không replay; mọi stop không chứng minh được phải báo unconfirmed |

Ghi chú lịch sử của lượt planning: khi đó chưa tạo code. P0/P1 có thể hoàn tất
khi chưa biết calibration thật. P2/P3 là gate quyền thao tác và bằng chứng thực,
không được hiểu yêu cầu viết phần mềm đã cho phép flash/homing/chạy robot.

Thao tác Arduino IDE dự kiến sau khi P0 hoàn tất:

1. Cài/chọn Teensy core theo [firmware README](README.md), mở sketch
   `ar4_j1_test`, chọn **Teensy 4.1 → USB Type Serial → Verify**. Kiểm tra core
   thực tế; bản 1.62.0 từng compile được chỉ là bằng chứng lịch sử.
2. Sau gate P2 và cấp phép upload: build profile READ_ONLY, nạp sketch J1,
   mở Serial Monitor, chọn newline; chạy `info`, `status`, `poll on`. Đọc được
   mẫu mới đúng địa chỉ, thao tác LS/E-stop khi motor không chuyển động, lưu log.
3. Thử Plotter read-only bằng `format plotter`, chuyển công cụ khi DISARMED;
   xác nhận nhãn/đơn vị/valid. Trở lại Monitor để vận hành v1 nếu Plotter không
   có input phù hợp; không ARM rồi mới đổi công cụ làm mất phiên USB.
4. Sau gate P3 và cấp phép chuyển động: nạp motion profile có envelope đã duyệt,
   đọc trạng thái, xác nhận enable, `arm`, dùng token vừa cấp để gửi một lệnh
   `move_counts` đã tính từ vị trí hiện tại. Giá trị count/speed/acc/max_ms được
   điền từ cấu hình bench, không copy ví dụ 600 RPM trong manual. Đợi kết quả,
   kiểm tra dừng và trở về DISARMED trước thử hướng ngược lại.
5. Sau mỗi bài: `stop`, xác minh dừng, `disarm`, lưu log/config/tiêu chí/số đo.
   Chỉ `disable` nếu cơ khí cho phép. P4 thử lỗi theo thứ tự offline → bench
   đứng yên → chuyển động hữu hạn với cơ chế dừng độc lập đã xác nhận.

Tests bắt buộc cho implementation:

- Codec: golden encoder âm/dương/biên int48, F5 biên int32, checksum, frame cắt,
  nối frame, noise, echo, sai address/function, timeout và reply trễ/start/complete.
- Parser/supervisor: input tràn/số lỗi/token hết hạn/tái dùng, move lúc chưa arm,
  gate read-only chặn mọi write opcode, chặn broadcast/group, không queue move.
- Fake clock/UART/GPIO: USB không đọc TX, RX flood, stop ưu tiên, timer wrap,
  stale feedback, driver reject, LS/E-stop, mất bus, host disconnect và host treo.
- Stop: ACK-only không đủ; encoder còn chạy hoặc feedback stale không confirmed;
  reply F5 cũ không hoàn tất thao tác mới; reset/clear/reconnect không re-arm.
- Bench: đo encoder/speed/sign, độ trễ phản hồi và dừng, tracking/error theo đơn vị
  riêng, GUI Plotter/Monitor; ghi cấu hình, tiêu chí và số đo, không gọi pass từ
  compile hoặc từ 17 unit tests/sáu integration suites của mock sáu trục trước đây.

## 9. Tổ chức công việc và kiểm chứng của lượt lập kế hoạch

Astra điều phối/review; một worker `gpt-6.1-sol`, effort `medium`, task
`/root/astra_j1_plan/sol_j1_review` đọc code/manual độc lập, không sửa file.
Khi triển khai, giao Sol Medium P0/P1 với ownership các file J1; Astra review
gates/stop/đơn vị trước P2. Investigation timing/protocol xuyên subsystem dùng
Sol High nếu phát sinh, build fix hẹp dùng Sol Low; không ghi đè file đồng thời.

Lượt này chỉ đọc workspace, trích text PDF hãng và kiểm tra tài liệu/đường dẫn;
không chạy lại ROS tests, firmware compile, mở cổng, flash hoặc điều khiển motor.
Pin USB/UART được đối chiếu thêm với
[PJRC Hardware Serial](https://www.pjrc.com/teensy/td_uart.html).
