# Vận hành AR4 bin picking — note lệnh terminal (bash)

Cập nhật 2026-12-09 (dọn codebase: script đo một lần / hand-eye tự viết đã xóa, bản cũ trong `backups/f_project_2026-12-09.tar.gz`).
Mọi lệnh viết cho **bash**. Số liệu calib hiện hành xem `PROJECT_MEMORY.md` mục 1; file này chỉ ghi cách làm.

Thứ tự một buổi chạy đầy đủ:
**0 terminal → 1 build (nếu sửa code) → 2 kiểm driver MKS → 3 chạy robot (homing) → 5 camera → 6 perception → gọi detect.**
Calib (mục 7) chỉ làm khi mới lắp, dời cam/thùng, hoặc robot lệch.

---

## 0. Mở terminal (mọi terminal mới)

```bash
echo $0                     # phải ra "bash"; nếu ra zsh thì gõ: bash
cd /home/tan/f_project
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

Hoặc gõ tắt `ar4` (alias trong `~/.bashrc` = 2 lệnh source ở trên), rồi `cd /home/tan/f_project`.

## 1. Build (chỉ khi sửa code C++/CMake/package)

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
# chỉ một gói:
colcon build --symlink-install --packages-select ar4_hardware --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

- Build dạng `--symlink-install` ⇒ sửa **yaml/launch/URDF** không cần build lại, chỉ cần **tắt và chạy lại launch**.
- Sửa **C++** (`ar4_hardware`, `ar4_perception`…) ⇒ phải build lại gói đó rồi chạy lại launch.

---

## 2. Cấu hình driver MKS (làm khi driver mới / bị reset / nghi sai cấu hình)

6 driver nối chung 1 bus RS485, địa chỉ 1..6 = J1..J6, baud 115200.
J1/J3/J5 Servo42D, J2 Servo57D, J4 Servo28D, J6 Servo35D. Manual: `src/ar4_hardware/docs/vendor/`.

`backend:=mks` đọc lại cấu hình 6 driver trước khi homing và **từ chối chạy** nếu sai. Mỗi driver phải là:

| Tham số | Giá trị | Ghi chú |
|---|---|---|
| Mode | J1, J2, J3, J5, J6: **SR_CLOSE**; J4: **SR_vFOC** (từ 2026-12-15; code nhận cả hai ở mọi khớp) | lệnh qua RS485, vòng kín encoder (CR_* là xung, SR_OPEN không có vòng encoder: bị từ chối). CLOSE êm hơn (gợn tốc độ giảm 1.4–4.8×) nhưng motor chạy **liên tục** ở Ma và giữ ở Hold ⇒ nóng hơn: Ma phải ≤ dòng định mức trên nhãn motor |
| MStep | **16** | 1 đơn vị tốc độ = 1 rpm. Code nhận cả 128 (1/8 rpm, tự quy đổi) nhưng **chưa kiểm trên driver thật**; đổi thì phải nhân HmSpeed ×8. Đừng đổi riêng MStep |
| HmSpeed | 180/30/60/240/60/60 (J1…J6) | lớn hơn `max_rpm` ⇒ từ chối |
| UartBaud | 115200 | |
| UartAddr | 1..6 | đúng J1..J6 |
| Respond | on | |
| Active | **off** | on ⇒ driver tự gửi báo cáo, làm loạn bus chung |
| Hm_Mode | limit sw | homing bằng công tắc |
| HmTrig | High | công tắc NC: COM→IN_1, NC→EGND |
| EndLimit | **off** | |

### 2.1 Lưu cấu hình trước khi sửa (chỉ đọc, không chạy motor)

Qua Teensy (đường đang dùng khi chạy robot):

```bash
ls -l /dev/serial/by-id/        # tìm usb-Teensyduino_USB_Serial_...-if00 -> ttyACM?
python3 scripts/mks_rs485.py --port /dev/ttyACM0 dump --save data/mks_config/dump_$(date +%F_%H%M).json
```

Hoặc qua adapter USB-RS485 (FT232R) cắm thẳng vào bus: `--port /dev/ttyUSB0` — khi đó **tách Teensy khỏi bus** (2 master sẽ đụng nhau).

### 2.2 Sửa bằng GUI

```bash
python3 scripts/mks_tool.py --mock      # xem giao diện trước, không cần phần cứng
python3 scripts/mks_tool.py             # thật: chọn Port, Baud 115200 -> Connect -> Read
```

- Sửa ô (vàng = chưa ghi) → **Write changed** → **Read** lại, kiểm ô xanh.
- Motion / GoHome / Set zero bị khóa tới khi tick **ARM** (chỉ dùng khi đã cho phép chạy motor).
- Qua Teensy: muốn jog phải tick **Live**, không thì watchdog Teensy (250 ms) cắt lệnh.
- **Đóng tool** trước khi chạy mục 3 — không bao giờ mở cùng một cổng bằng 2 chương trình.

### 2.3 Teensy passthrough (chỉ khi cần nạp lại)

Firmware: `tests/mks_passthrough/mks_passthrough/mks_passthrough.ino` — chỉ chuyển byte USB↔RS485 (`Serial5`, pin 20/21)
+ an toàn tại chỗ: E-stop pin 39, mất host 250 ms / đóng USB trong 2 s sau lệnh chạy ⇒ gửi F7 cho cả 6 driver, chốt tới khi nhả E-stop **và** mở lại cổng.
Không có IK/PID/planner trên Teensy.

Nạp: Arduino IDE (`/home/tan/AppImages/arduino_ide.appimage`, cần core Teensy) → Board **Teensy 4.1**, USB Type **Serial**
(FQBN `teensy:avr:teensy41:usb=serial`) → Upload. Sau khi nạp: `ls -l /dev/serial/by-id/` phải thấy Teensy.
Lần nạp trước (2026-11-20) dùng arduino-cli giải nén tạm từ AppImage — không còn sẵn, cần cài lại nếu muốn dùng dòng lệnh.

---

## 3. Chạy robot

### 3.1 Mock (mặc định, không phần cứng — chạy thử trước)

```bash
ros2 launch annin_ar4_moveit_config demo.launch.py                    # MoveIt + RViz, motor giả
ros2 launch annin_ar4_moveit_config demo.launch.py use_rviz:=false    # không RViz
```

Thử đường RS485 bằng driver MKS giả (2 terminal):

```bash
python3 scripts/mks_sim.py                                            # in ra cổng ảo, vd /dev/pts/7
ros2 launch annin_ar4_moveit_config demo.launch.py backend:=mks port:=/dev/pts/7
```

### 3.2 Robot THẬT

> ⚠️ `backend:=mks` **homing cả 6 khớp ngay khi khởi động** (`home_order: "123456"` trong `src/ar4_hardware/config/mks_mk3.yaml`),
> mỗi khớp chạy tới công tắc rồi lùi 3° và đứng yên.
> Robot **không có phanh**: mất nguồn/F7 ⇒ J2/J3 có thể rơi. Tay luôn đặt trên E-stop.

Trước khi chạy:
- Bật nguồn 24 V driver, cắm USB Teensy, E-stop đã nhả.
- Không có chương trình nào đang mở cổng Teensy (`mks_tool.py`, `mks_rs485.py`…). Kiểm: `fuser -v /dev/ttyACM*`.
- Teensy có thể đổi `ttyACM0` ↔ `ttyACM1` ⇒ dùng đường `by-id` cố định:

```bash
ls -l /dev/serial/by-id/
mkdir -p log
ros2 launch annin_ar4_moveit_config demo.launch.py backend:=mks \
  port:=/dev/serial/by-id/usb-Teensyduino_USB_Serial_18441150-if00 \
  2>&1 | tee log/run_$(date +%F_%H%M).log
```

(Số serial `18441150` là Teensy đang dùng; thay Teensy khác thì sửa theo `ls -l /dev/serial/by-id/`.)

- Homing có thể mất vài phút; MoveIt/RViz chỉ mở **sau khi** homing xong.
- Homing lỗi ⇒ `ros2_control_node` thoát ⇒ cả launch tự tắt; đọc lý do trong file log.
- RViz: kéo marker → **Plan** → **Execute**. Lần đầu để Velocity/Accel Scaling 0.3–0.5.
- Dừng: `Ctrl+C` hoặc E-stop. Sau E-stop: nhả E-stop → chạy lại launch (Teensy chỉ mở khóa khi cổng được mở lại).
- Lỗi `following` (khớp lệch setpoint > `follow_deg` 5°) ⇒ mọi trục dừng: kiểm vật cản/quá tải/dây rồi chạy lại.

---

## 4. Theo dõi khi đang chạy (terminal khác, sau mục 0)

```bash
ros2 topic echo /joint_states            # góc khớp (rad), xem thứ tự trong "name:"
ros2 topic echo /diagnostics             # lỗi bám, tuổi mẫu encoder, E-stop, fault từng driver
ros2 control list_controllers
ls -l /dev/serial/by-id/                 # Teensy đang là ttyACM mấy
```

---

## 5. Camera Astra Pro (eye-to-hand)

Lần đầu trên máy mới (cần sudo): `scripts/install_camera_usb_rules.sh`, rồi rút–cắm lại cam.

Chạy cam **cho perception** (màu 640×480 + depth đã đăng ký vào lưới màu + intrinsics đã calib):

```bash
scripts/start_camera.sh depth_registration:=true \
  color_info_url:=file:///home/tan/f_project/data/calib/astra_color_640x480.yaml
```

Kiểm:

```bash
ros2 topic hz /camera/rgb/image_raw                  # ~30 Hz
ros2 topic hz /camera/depth/image_raw                # ~29 Hz
ros2 topic echo --once /camera/rgb/camera_info       # K phải khớp yaml:
grep -A8 camera_matrix data/calib/astra_color_640x480.yaml
```

- Thiếu `depth_registration:=true` hoặc chạy 720p ⇒ pipeline log "depth must be registered..." mỗi 2 s.
- Depth không lên (chỉ thấy màu) ⇒ rút–cắm lại cam.
- Xem point cloud: `rviz2 -d src/ros2_astra_camera/astra_camera/rviz/pointcloud.rviz`.

---

## 6. Perception (SIFT + depth/ICP → pose hộp sữa + điểm hút)

Cần cam chạy như mục 5. Launch tự phát static TF `world → camera_link` từ `data/calib/camera_world.yaml`.

```bash
ros2 launch ar4_perception pipeline.launch.py 2>&1 | tee log/pipeline_$(date +%F_%H%M).log
```

`pipeline.yaml` để `continuous: false` ⇒ node **chỉ chạy khi gọi detect** (lấy median 5 khung depth, timeout 3 s).
Kết quả chỉ phát 1 lần mỗi lần gọi ⇒ **mở các terminal xem kết quả TRƯỚC**, rồi mới gọi detect:

```bash
ros2 topic echo /ar4_pipeline/pick_pose          # PoseStamped điểm hút được chọn
ros2 topic echo /ar4_pipeline/poses              # PoseArray tất cả hộp (frame hộp theo model PLY)
ros2 run rqt_image_view rqt_image_view /ar4_pipeline/debug_image   # ảnh debug: ROI, hộp, trục, dòng pose
```

```bash
ros2 service call /ar4_pipeline/detect std_srvs/srv/Trigger
```

- `detect` trả `success: false`: không đủ khung đồng bộ màu/depth (lệch > 30 ms), hoặc "floor rejected" (cam bị dời / TF cũ ⇒ calib lại mục 7.3).
- Sửa `src/ar4_perception/config/pipeline.yaml` ⇒ chỉ cần tắt + chạy lại launch.
- PPF tắt mặc định (`ppf_enable:=false`, chậm và sai — không bật).

Công cụ phụ:

```bash
ros2 launch ar4_perception sift_detection.launch.py               # chỉ SIFT 2D (node cũ)
python3 scripts/capture_template.py --out models/milk_new_$(date +%F)   # phím 1-6 chụp 1 mặt, b = chụp nền thùng trống
```

- ⚠️ `capture_template.py` mặc định ghi đè `models/milk` = template pipeline đang dùng ⇒ luôn ghi ra thư mục mới,
  kiểm xong mới chép đè (hoặc chạy pipeline với `template_dir:=/home/tan/f_project/models/milk_new_...`).

---

## 7. Calibration

### 7.1 Zero khớp robot (`home_deg`) — khi robot thật lệch so với RViz

Nguyên lý: góc khớp tại công tắc (`home_deg`) quyết định zero. Cách làm (đã dùng 2026-11-12 và 11-27):

1. Chạy robot thật (mục 3.2), dùng MoveIt đưa robot tới **đúng tư thế 0 thật** (đo thước đo góc / ê-ke).
2. Đọc `/joint_states` ở tư thế đó, đổi sang độ (rad × 57.2958) ⇒ được `d` cho từng khớp.
3. Sửa `src/ar4_hardware/config/mks_mk3.yaml`: `home_deg_mới = home_deg_cũ − d`
   (vd J2: −31 với đọc +4.45° ⇒ −35.5).
4. Dời giới hạn khớp đó trong `src/annin_ar4_description/config/mk3.yaml` cùng một lượng
   (phía công tắc = `home_deg` ± 2°, đầu kia = công tắc + hành trình Annin; xem chú thích đầu file).
5. Tắt + chạy lại launch (homing lại). Kiểm lại tư thế 0.

Tham số khác trong `mks_mk3.yaml`: `ratio` (vòng motor / vòng khớp), `sign`, `max_rpm`, `acc`, `follow_deg`, `home_timeout_s` — có chú thích trong file; không đổi khi chưa đo.

### 7.2 Intrinsics camera màu 640×480 (ChArUco) — khi đổi cam/độ phân giải

Bảng in sẵn: `data/calib/charuco_a4_7x5_36mm.pdf` (in 100 %, đo lại ô 36 mm).

```bash
# cam chạy như mục 5 nhưng KHÔNG cần color_info_url
python3 scripts/charuco_calib.py capture --out data/calib/intrinsics_640x480_$(date +%F)
python3 scripts/charuco_calib.py intrinsics --images data/calib/intrinsics_640x480_$(date +%F) \
  --out data/calib/astra_color_640x480_$(date +%F).yaml --fix-k3
python3 scripts/charuco_calib.py selftest
```

- Ghi ra file có ngày, so với bản đang dùng rồi mới chép đè `data/calib/astra_color_640x480.yaml` (giữ bản cũ), sau đó làm dòng "Intrinsics" ở bảng 7.3.
- Chụp ~40+ ảnh: bảng ở 4 góc ảnh, nghiêng 35–50° theo 4 hướng, vài ảnh xa 0.8–0.9 m.
- Mặc định `--out` của `intrinsics` là file 1280×720 ⇒ luôn truyền `--out`.

### 7.3 Khi DỜI CAM hoặc DỜI THÙNG — phải làm lại gì

| Dời gì | Làm lại |
|---|---|
| Cam | TF `data/calib/camera_world.yaml`, `depth_correction`, `roi_poly_px`/`roi_px`, kiểm `depth_shift_px` |
| Intrinsics (7.2) | chạy lại cam (driver chỉ nạp `color_info_url` lúc khởi động) + làm lại (a)(b) dưới đây (đều đọc `astra_color_640x480.yaml`) |
| Thùng | như dòng Cam **+** vị trí thùng trong `src/annin_ar4_description/urdf/ar.urdf.xacro` (`box_rear_y`…) **+** `bin_crop_m`, `bin_floor_z_m` trong `pipeline.yaml` |

Dời cam mà không làm lại TF ⇒ crop 3D sai chỗ **không báo lỗi**, đáy bị từ chối ("floor rejected").
Sao lưu trước khi sửa:

```bash
tar czf backups/calib_pipeline_$(date +%F)_pre.tar.gz data/calib/camera_world.yaml src/ar4_perception/config/pipeline.yaml
```

**(a) `depth_correction` + TF world→camera_link** — quy định 2026-12-09: calibration chỉ dùng plugin MoveIt
(mục 7.4), không viết tool mới. Bộ hiện hành (`camera_world.yaml` + `depth_correction` 11-26/11-28) được fit bằng
script tạm `.cache/charuco/fit_floor.py`, `cam_world2.py` — **đã xóa 12-09**, còn trong `backups/f_project_2026-12-09.tar.gz`
(`f_project/.cache/charuco/`). TF mới phải giữ `child: camera_link` (launch kiểm); chép `depth_correction` vào `pipeline.yaml`.

**(b) ROI lòng thùng**: `roi_poly_px` trong `pipeline.yaml` = lòng thùng URDF chiếu qua TF cam ⇒ tính lại khi TF đổi.
(Cách dùng marker ArUco `scripts/aruco_tools.py bin-roi` đã xóa 12-09, còn trong backup.)

**(c) `depth_shift_px`** (lệch đăng ký depth↔màu theo phương ngang, hiện 9): đo trên hộp nằm phẳng; giá trị phụ thuộc khoảng cách cam.

Xong (a)(b)(c): **tắt + chạy lại `pipeline.launch.py`** (và launch robot nếu sửa URDF thùng). Gọi detect thử trên thùng trống + có hộp.

### 7.4 Hand-eye (cam ↔ robot) — chỉ dùng plugin MoveIt, CHƯA đạt

- **Chỉ dùng plugin `moveit2_calibration`** (quy định 2026-12-09, không viết script hand-eye mới): chạy cạnh launch robot (mục 3.2)
  `ros2 launch annin_ar4_moveit_config handeye_rviz.launch.py` (RViz thứ 2, panel HandEye, eye-to-hand, ChArUco 7×5 trên mặt bích).
  Nút Plan/Execute của GUI **chạy robot** ⇒ chỉ dùng khi được phép. Solver nên dùng: Park1994.
- Các lần 11-27, 11-30, 12-09, 12-11 đều **không đạt** (closure ≥ 14 mm / 4.8°, ngưỡng ≤ 12 mm / 3°; lỗi FK do khe hở/zero J5) ⇒ chưa thay TF.
- "Reprojection error: X m, Y rad" = RMS sai số AX=XB (dịch, quay). Bản upstream in **đảo** nhãn; đã sửa 12-11 (`handeye_solver_base.h`, có trong `patches/moveit2_calibration.patch`) — log/ảnh trước 12-11 phải đọc X là rad, Y là m. Khi panel đã publish kết quả, `camera_color_optical_frame` có 2 parent (driver + plugin) ⇒ đóng RViz hand-eye trước khi chạy perception.
- TF cam đang dùng là `camera_world.yaml` (mục 7.3a), không phải hand-eye. Kết quả plugin ra frame **optical**;
  `pipeline.launch.py` chỉ nhận `child: camera_link` ⇒ phải đổi frame trước khi thay `camera_world.yaml`.


### 7.5 Đo sai số gắp bằng ArUco 30–33 (thay cho hand-eye)

- Marker DICT_4X4_50 ID 30–33, cạnh viền đen 46 mm (bản in 92 %), đặt phẳng trong thùng, cách thành ≥ 60 mm. **Tháo bảng ChArUco khỏi mặt bích.**
- Cần: launch robot đã homing (mục 3.2) + cam (mục 5). Script tính vị trí marker trong world bằng `camera_world.yaml`, đưa mặt bích (`ee_link`) hướng xuống tới cao 80 mm (`--height-mm`, 12-11 nâng từ 30) trên tâm marker (PTP tới trên miệng thùng → LIN thẳng xuống → LIN lên; tốc độ 10 % = 1,5 °/s từ 2026-12-15, 90° mất ~1 phút; `--speed` tối đa 0.3). Mỗi chuyển động chờ Enter.
  ```bash
  python3 scripts/aruco_touch.py --plan-only   # chỉ nhận marker + IK + lập kế hoạch, robot KHÔNG chạy
  python3 scripts/aruco_touch.py               # chạy thật: đo lệch tâm mặt bích ↔ tâm marker bằng thước
  python3 scripts/aruco_touch.py --roi         # xem ROI thùng + marker trên ảnh đã undistort (không cần robot)
  ```
- Marker gần phía robot (y > ~−0.27): đường thẳng đi qua điểm kỳ dị cổ tay (J5 = 0) ⇒ script tự dùng PTP (mặt bích vẫn hướng xuống, đường cong ngang ~3 cm).
- `--roi`: xanh lá = `roi_poly_px` (kéo góc, `s` ghi vào `pipeline.yaml`, `r` đọc lại, `q` thoát; chạy lại pipeline mới có hiệu lực), vàng/cam = `bin_crop_m` ở đáy/miệng qua `camera_world.yaml`, marker xanh lơ/đỏ = trong/ngoài ROI kèm xyz world. Đặt marker sát 4 góc đáy trong để so.
- Đọc kết quả: lệch ≤ 3 mm ⇒ đủ cho gắp; lệch đều một hướng ⇒ bù hằng; lệch lung tung ⇒ căng đai J5.

---

## 8. Test (không chạy robot)

```bash
scripts/test_ar4_hardware.sh                                       # ar4_hardware, chỉ mock
colcon test --packages-select ar4_perception annin_ar4_moveit_config && colcon test-result --verbose
python3 scripts/test_mks_rs485.py                                  # codec MKS
python3 scripts/charuco_calib.py selftest
```

## 9. Sự cố hay gặp

| Triệu chứng | Xử lý |
|---|---|
| `cannot open /dev/ttyACM0` | Teensy đổi sang ttyACM1 ⇒ dùng `port:=/dev/serial/by-id/...` |
| Không thấy ttyACM, `lsusb` ra `16c0:0478` | Teensy đang ở bootloader (HalfKay) ⇒ nạp lại firmware (2.3) hoặc rút–cắm |
| Bus im sau E-stop / sau khi tool tắt giữa chừng | Teensy đã chốt F7 ⇒ nhả E-stop, đóng hết chương trình giữ cổng, chạy lại |
| Homing lỗi "encoder lost" / 1 driver không trả lời | kiểm nguồn driver đó, dây RS485 tại khớp; `mks_rs485.py dump` xem đủ 6 driver |
| 2 chương trình cùng cổng | `fuser -v /dev/ttyACM*` rồi tắt bớt |
| Cam chỉ có màu, không depth | rút–cắm lại cam |
| `detect` báo floor rejected | cam bị dời ⇒ mục 7.3 |
