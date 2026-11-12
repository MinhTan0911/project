# Project memory — AR4 bin picking

Cập nhật: **2026-11-10 14:50, Asia/Ho_Chi_Minh**. File memory duy nhất của `/home/tan/f_project`; quy tắc ở [AGENTS.md](AGENTS.md).
Kết quả test ghi ở đây là bằng chứng lịch sử, không phải kết quả của phiên mới.
Bản đầy đủ trước khi rút gọn: `backups/PROJECT_MEMORY_full_2026-10-23.md.gz` (log 10-02 → 10-22, Codex, J1/manual/Tê 42), `backups/PROJECT_MEMORY_full_2026-11-10.md.gz` (thêm log perception 10-22 → 10-23) (`zcat` khi cần).

## 1. Trạng thái và quyết định hiện hành

- ROS 2 Jazzy, Ubuntu 24.04; robot **AR4 mk4, công tắc hành trình cơ** (user 2026-11-12; trước ghi mk3 — trong Annin mk3 = mk4: cùng limit, l6, offsets, mesh `ar4_mk5`; project vẫn dùng `ar_model` mk3) 6 DOF `joint_1`…`joint_6`. Gốc workspace không có git (`src/ros2_astra_camera` có git riêng).
- **PC/MoveIt2/JTC:** IK/FK, collision, lập/lấy mẫu quỹ đạo, đổi đơn vị motor. **Teensy 4.1:** USB, RS485, setpoint/feedback, limit/E-stop/timeout. **MKS:** đóng vòng motor. Không IK/PID/planner trên Teensy.
- Hoãn phanh. Chỉ test mock và compile firmware; **chưa flash, homing hay chạy robot**.
- Camera Astra Pro eye-to-hand, vị trí hiện **tạm** (sát tường). Ảnh màu qua UVC (MJPEG 1280×720@30/15), depth 640×480 qua OpenNI, chưa đăng ký depth↔màu.
- **Pipeline perception (user chốt 2026-10-22):** frame màu → ROI pixel → pre-processing (trừ nền tùy chọn + CLAHE) → SIFT + homography (`sift_detector_node`, template `models/milk`, hộp sữa Vinamilk 6 mặt) → PPF + ICP (chưa làm; giữ lib `input_validator`/`preprocessor` để lọc cloud).
- Vật PPF trước đó: tê Ø27 (ID 27, OD 33, STL `/home/tan/Downloads/1_ongnhuaT.STL`, chưa copy vào workspace) đã thay hẳn Tê 42 (đã xóa). Vật detect hiện tại: hộp sữa Vinamilk.
- Build cả workspace: `colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release` (chạy trong `bash`; shell mặc định là zsh).

## 2. Phần đã triển khai

**Điều khiển robot (2026-11-10, gốc Annin `ar4_ros_driver` main/Jazzy)** — `src/annin_ar4_description` (URDF mk3, J6 = `l6_length` 41 mm nguồn duy nhất, mesh ar4_mk5, không gripper), `src/ar4_custom_ik_plugin` (IK giải tích từ project cũ), `src/annin_ar4_moveit_config` (MoveIt, tip `ee_link`, `demo.launch.py` chạy trên MksSystem **mock**, test `test_urdf_consistency`), `src/ar4_hardware/urdf/ar4_mks.urdf.xacro` (URDF + ros2_control MksSystem). DH chuẩn d1 −169.78, a1 64.15, a2 305, d4 222.94, tool_z 41 mm.

**Hardware/mock** — [src/ar4_hardware](src/ar4_hardware/README.md), chi tiết [verification.md](src/ar4_hardware/docs/verification.md):
- Plugin `ar4_hardware/MksSystem` (Jazzy 4.48.0), worker riêng không chặn `read()/write()`, mock/JTC 60 Hz.
- Giao thức USB riêng của project (frame 128 B, CRC32, session/sequence/deadline, ACK/NACK); bridge dùng chung firmware+mock: watchdog, limit/E-stop, không tự reset, reconnect không replay.
- Mock có động học/trễ, không echo lệnh. `/joint_states`, `/diagnostics`. Chuyển đổi đơn vị bằng bảng (cả J5 phi tuyến), giá trị synthetic. URDF mock chỉ là fixture.
- Firmware [firmware/README.md](firmware/README.md): backend `UnverifiedBus` cố ý tắt (không RS485, không ARM). Test J1 riêng: [tests/j1_bench](tests/j1_bench/README.md), P0/P1 pass host + compile, P2–P4 chưa thử.

**Tool MKS qua USB-RS485 (PC trực tiếp, không qua Teensy)** — `scripts/mks_tool.py` (GUI Tkinter 6 trục, `--mock`), `scripts/mks_rs485.py` (codec FA/FB + `dump`), `scripts/test_mks_rs485.py`; cách dùng ở [hardware_identification.md](src/ar4_hardware/docs/hardware_identification.md). Đã `dump` đọc thật 2026-11-10 (chưa Write/Motion).

**Perception** — `src/ar4_perception`: `sift_detector` lib + node + 5 gtest, `config/sift_detection.yaml` (`roi_px: [438,56,414,404]` (đo lại 2026-10-23 lần 2, thùng đã dời; `data/sift_background.png` không còn khớp)), `launch/sift_detection.launch.py`, `scripts/capture_template.py` (chụp template, phím `b` chụp nền → `data/sift_background.png`). Backup bản 3D cũ: `backups/ar4_perception_2026-10-22.tar.gz`. Dữ liệu mô phỏng tê Ø27 (có nhãn SIMULATED): `data/sim_tee27/`.

**Camera driver** — `src/ros2_astra_camera`: launch `astra_pro_jazzy.launch.py` có arg `color_width/height/fps`, `uvc_camera_format` (mjpeg | yuyv 10/5 fps); đã sửa segfault khi mode UVC sai.

## 3. Phần cứng

- USB `Serial`; RS485: **user nối module TXD/RXD vào pin 21/20 = `Serial5` (RX5/TX5)** (2026-11-10; trước ghi `Serial1` RX0/TX1 — đã thay, firmware `ar4_mks_bridge`/j1_bench vẫn giả định Serial1), transceiver tự chuyển chiều.
- LS J1…J6 pin **26,27,28,32,30,31** (`INPUT_PULLDOWN`, HIGH = chạm, không phát hiện đứt dây). E-stop pin **39** `INPUT_PULLUP` LOW-active.
- J1/J3/J5 Servo42D; J2 Servo57D; J4 Servo28D; J6 Servo35D. Manual RS485 V1.0.6 ở `src/ar4_hardware/docs/vendor/` (áp dụng cả 28D/35D; dấu CW/CCW trong manual không nhất quán). Daisy-chain 1 bus qua adapter FT232R `/dev/ttyUSB0`; **đã đọc bằng tool 2026-11-10: addr 1..6 (J1..J6), 115200, cả 6 trả lời**, tất cả Mode = CR_vFOC. Chưa xác minh firmware, dấu/zero/gearing/limits, quan hệ vít me J5.
- User không có manual/firmware revision; agent tự tìm, không bắt user tìm.
- UVC màu không có điều khiển focus (ống kính cố định); chỉ có brightness/contrast/sharpness/WB/…

## 4. Kiểm chứng (lịch sử)

- `ar4_hardware`: 17 unit + 6 kịch bản JTC + 6 fault case pass (2026-10-02); 2026-11-10 colcon test 36/36 pass sau khi nới bảng mock ±3.2 rad. Firmware Teensy compile OK, không upload; toolchain ở `/tmp` có thể đã mất.
- 2026-10-23: rebuild cả workspace OK; `colcon test` ar4_perception + ar4_hardware 52 test, 0 lỗi.
- Test DDS cần quyền host (sandbox chặn socket).

## 5. Việc còn lại

- Perception: gắn cam cố định → đo lại ROI, chụp lại nền màu/depth → trừ nền bằng depth (bóng đổ lọt mask màu; nửa dưới thùng mất depth ở vị trí tạm, nghi phản xạ IR) + căn depth↔màu → PPF. Đánh giá nhiều tư thế/mặt; nhiều vật (detector hiện chỉ trả 1 mặt tốt nhất); khóa auto exposure/WB; calib intrinsics 720p (`rgb/camera_info` cy=479.5 sai); ý tưởng ArUco 4 góc thùng để ROI tự bám (chưa làm).
- Driver: service UVC (`CHECK_NOTNULL` ~dòng 529/601) vẫn có thể crash nếu gọi sau khi mode bị từ chối; README driver chưa ghi arg mới. Cảnh báo OpenNI priority do `ulimit -r`=0 (cần sudo, chưa sửa).
- MKS tool: đối chiếu vài giá trị dump với màn hình driver; Mode đang CR_vFOC (xung) → muốn chạy qua RS485 phải đổi SR_*. Chưa thử Write/Motion.
- Điều khiển: đo thật độ dài J6 (tâm trục J5 → mặt bích) và các khâu; dấu/zero khớp ↔ encoder MKS; limit thật; TCP giác hút (hiện chỉ `ee_link`); chọn backend thật (Teensy bridge có giám sát vs PC trực tiếp — chưa quyết).
- Hardware: USB serial thật, codec MKS thật, homing phía PC, calibration, tolerance JTC thật, scene AR4; chưa thử encoder/stop/setpoint thật.
- Suction cho tê Ø27 chưa tính lại (khuyến nghị cũ cho Tê 42 đã bỏ).

## 6. Nhật ký gần đây

Mẫu: `ngày giờ — yêu cầu; file thay đổi; quyết định; kiểm tra đã chạy; giới hạn; bước tiếp`.

(Log 2026-10-22 → 10-23 về perception đã chuyển vào `backups/PROJECT_MEMORY_full_2026-11-10.md.gz`.)

### 2026-11-01 — Ngưỡng riêng cho end_a/end_b
- Yêu cầu (ý thầy): scale end_a/end_b cùng cỡ các mặt khác, dùng knn + threshold riêng cho 2 end; mặt khác threshold riêng.
- Đổi: `models/milk/end_b.png` ×1.6 (161×113 → 258×181, gốc `backups/end_b_2026-10-23_161x113.png`); end_a 257×178 đã cùng tỉ lệ (end ≈ cao front × cao long), giữ nguyên. `SiftConfig::face_min_inliers` (map) + param `face_min_inliers` song song `faces` (yaml `[20,20,20,20,10,10]`); `scripts/sift_report_images.py` theo cùng luật; gtest `FaceMinInliersOverridesOnlyThatFace`; README.
- Quyết định: knn(k=2)+ratio có sẵn, không viết matcher mới; không phóng end lên ~650 px (×2 làm inlier sai end_a 5 → 9). Chưa làm "gom cụm keypoint" kiểu vote không homography.
- Kiểm tra: đo offline trên `docs/images/sift_report/00_frame_raw.png` (không có end ngửa): inlier sai end_a 5, end_b 0 (scale 1.6). Build Release ar4_perception OK, 8/8 test SIFT pass; node chạy với yaml thật đọc `face_min_inliers` = [20,20,20,20,10,10], không lỗi.
- Lưu ý: pre-check cần ≥ 10 ratio match → end_b (2–3 match live) vẫn không tới RANSAC; ý "gom cụm + knn + threshold" của thầy chưa rõ (vote theo cụm không homography, hay ngưỡng khoảng cách tuyệt đối) → đã hỏi user.
- Giới hạn: ngưỡng 10 dựa trên 1 frame; chưa thử live với mặt end ngửa (end trong scene rất nhỏ, ratio match 2–16).
- Tiếp: user đặt hộp ngửa end → chạy `scripts/sift_report_images.py`, chỉnh ngưỡng end; nếu vẫn ít inlier thì chụp lại template end gần hơn hoặc thử vote theo cụm.
- 2026-11-01 (sau): thầy yêu cầu scale end **bằng đúng kích thước front cả dài lẫn rộng** (kéo giãn không đều). Thêm `SiftConfig::stretch_to_front` + param/yaml `stretch_to_front: [end_a, end_b]`: resize template end về cỡ front (648×245) để detect SIFT rồi chia tọa độ keypoint về cỡ gốc (homography/aspect/kích thước vẫn theo mặt thật). Trả `end_b.png` về bản gốc 161×113 (bỏ ×1.6). Script report theo cùng luật. gtest `StretchedEndKeepsItsOwnSize` (đổi test: end_a thật dán 0.8 **không detect được** khi kéo giãn). Build OK, 9/9 test SIFT pass; node đọc param OK.
- Đo offline: end_a giãn kém hơn (48 → 25 ratio match trên ảnh tổng hợp; ở cỡ thùng 16–17 → 6–10 inlier), end_b khá hơn chút (0–4 → 5); inlier sai trên frame thật không đổi (≤ 6). Đang bật theo yêu cầu; tắt bằng `stretch_to_front: []`. Cần so sánh live bật/tắt với mặt end ngửa.

### 2026-11-01 14:20 — Chụp lại end_a/end_b + so sánh detector (SURF)
- Yêu cầu: chụp lại end_a/end_b rồi scale; thầy gợi ý chuyển SURF (cân bằng tốc độ/độ chính xác).
- Đổi: `models/milk/end_a.png` 266×186 (214 kp), `end_b.png` 320×234 (95 kp, mờ, nhiều nền trắng); bản cũ `backups/end_{a,b}_2026-10-23.png`. Scale vẫn bằng `stretch_to_front` lúc chạy (không sửa file). Frame đo lưu `data/bench_frame_2026-11-01_end_a_up.png` (4 hộp, 1 hộp đứng end_a ngửa ở góc trên trái).
- SURF: OpenCV hệ thống 4.6 (Ubuntu dfsg) **không có `xfeatures2d`** → muốn SURF phải build OpenCV+contrib NONFREE từ source, lệch với cv_bridge/ROS. Chưa làm, hỏi user.
- Benchmark Python, frame trên, ROI, upscale 2, CLAHE, ratio 0.75 (mặt/ratio-match/inlier): SIFT detect 156 ms, front 85/70, long_b 52/47, back 48/20 (sai vị trí), end_a 12/7, end_b 3/0. AKAZE 79 ms, front 47/43, long_b 38/32, end_a 2/0. BRISK 61 ms, front 48/43, long_b 27/22, end 0. ORB(5000) 482 ms, kém hơn. SIFT+stretch: end_a 14/5 (kém hơn 12/7).
- end_a: 11/12 ratio match nằm đúng vùng mặt end (upscale 3: 14/20) nhưng RANSAC chỉ 7 inlier (< 10) → ủng hộ ý "gom cụm match + ngưỡng" thay homography cho end. Chưa làm.
- Camera vẫn đang chạy nền (start_camera.sh 1280×720). Chưa build/test lại (không đổi code).
- 14:40: end_b chụp lại từ **ảnh điện thoại** (user gửi, 3072×4080): cắt mặt end (x 1052–2310, y 1578–2502, gồm viền sọc), INTER_AREA về 266×195 (cùng px/mm với end_a 266×186). 599 kp (có CLAHE) vs 266 của bản Orbbec mờ (`backups/end_b_2026-11-01_orbbec_320x234.png`). Frame bench (không có end_b ngửa): end_b 0/0 match sai, có stretch 6/4. Lưu ý: template từ đt khác màu/độ nét so với cam → cần thử live với end_b ngửa.

### 2026-11-01 15:00 — Tắt stretch + thử ý thầy "knn → nhóm đặc trưng → tìm scale → đưa về cùng scale" cho 2 mặt end
- User: tắt `stretch_to_front` (yaml `[]`, code giữ). Frame mới `data/bench_frame_2026-11-01_both_ends_up.png`: hộp đứng end_a (ROI ~(75,135)) và end_b (~(182,128)).
- Prototype Python (scratchpad, chưa vào C++): (1) knn+ratio toàn ROI ×2 → gom match theo vị trí (R 60 px) → scale = median(size kp scene/template); (2a) thu template về scale đó, match lại trong vùng; (2b) cắt vùng scene 120 px quanh end, phóng ×2–6, match.
- Kết quả: vòng 1 định vị đúng nhóm cả 2 end nhưng chỉ 5 (end_a) / 4 (end_b) match; frame không có end vẫn ra nhóm sai end_a 8 match. (2a) không tăng. (2b) mặt end thật: ratio 0.75 → 9–22 match / 4–9 inl; ratio 0.85 → 32–55 / 9–15 inl. Vùng KHÔNG có end cùng cỡ: ratio 0.75 → tới 14 match / 5 inl (hộp nằm có viền sọc giống end_a); ratio 0.85 → 11–45 / 6–12 inl. **Không tách được đúng/sai bằng ngưỡng** ở độ phân giải hiện tại (mặt end ~60–70 px).
- Không sửa code C++; không build lại (chỉ đổi yaml, symlink-install).
- Tiếp (chờ user/thầy): đưa cam gần hơn/độ phân giải cao hơn cho mặt end, hoặc nhận hộp đứng bằng hình học (depth/footprint nhỏ) rồi dùng SIFT chỉ phân biệt end_a/end_b trong vùng đó.

- 15:20: thảo luận model 3D + texture + SIFT (PnP): frame both_ends, match mọi template rơi vào hộp đứng end_a 19 (riêng end_a 5), end_b 8 (riêng 4), sàn 0 — chưa lọc hình học. Đề xuất: calib intrinsics 720p trước, đo kích thước hộp, thử PnP offline Python rồi mới vào C++. Chờ user chọn. Cửa sổ capture_template đã đóng; camera vẫn chạy nền.

### 2026-11-01 16:00 — Model 3D hộp sữa có texture
- Yêu cầu: làm model 3D hộp sữa có texture (để SIFT + PnP sau). Webcam mới chưa nhận (không có `/dev/video*`, USB chỉ có Jieli audio/HID); đã tắt node Astra (đang chờ thiết bị).
- Kích thước user đo: **120 × 45 × 30 mm** (hộp 180 ml); khớp tỉ lệ template 669:245:187.
- Thêm `models/milk/box_model.yaml` (size + góc TL/TR/BL 3D của từng template, khung: gốc tâm hộp, x dài end_a(-60, đáy sọc)→end_b(+60, nắp hàn), front z=+15), `scripts/build_box_model.py` (kiểm tra: góc nằm trên mặt hộp, vuông, pháp tuyến ra ngoài, tỉ lệ khớp template ±15%, không trùng mặt; `template_to_box()` pixel→mm cho PnP; xuất `models/milk/box.obj` + `box.mtl` dùng PNG template làm texture; render `docs/images/box_model/box_model_views.png`).
- Kiểm tra: script chạy, self-check pass, 6/6 mặt OBJ pháp tuyến ra ngoài (sửa winding sai lần đầu). Chưa nạp thử bằng viewer (không có open3d/trimesh).
- Chưa xác minh trên hộp thật: long_a ở cạnh trên front (y=-22.5) và chiều xoay trong mặt của end_a/end_b — user hẹn tự kiểm sau, sửa trong yaml rồi chạy lại.
- Tiếp: user xác nhận bố cục; calib intrinsics 720p; thử PnP offline trên 2 frame lưu.

### 2026-11-10 — Tool cấu hình 6 driver MKS qua USB-RS485
- Yêu cầu: xem/sửa cấu hình cả 6 driver cùng lúc như tool hãng, đầy đủ chức năng; 6 driver daisy-chain, addr 1..6, 115200; lệnh motion có nhưng khóa (ARM + xác nhận); UI đơn giản.
- Thêm `scripts/mks_rs485.py` (codec FA/FB checksum 8-bit, `Bus` có lock + bỏ qua frame lạ, đọc 0x47/0x48, ghi từng lệnh đơn nhóm theo mã lệnh, addr/baud ghi cuối, 9D chỉ ghi, `FakeSerial` mặc định manual, CLI `dump`), `scripts/mks_tool.py` (GUI Tkinter 1 cửa sổ: bảng 27+4 tham số × 6 trục, trạng thái live 0x48, Release/Restart từng trục, khung Motion F4/F5/F6/F3/92/91/80/3F khóa ARM, STOP ALL = F7 từng addr), `scripts/test_mks_rs485.py`; mục mới trong `src/ar4_hardware/docs/hardware_identification.md`.
- Quyết định: không dùng 0x46 (byte Set 0 đọc ra FF), không MODBUS/FC/FD/FE/36/FF; Motion từ chối nếu Mode < SR_OPEN; dòng max 5200 mA cho 57D, 3000 cho 42D/28D/35D.
- Kiểm tra: self-check pass (checksum 9 ví dụ manual, frame F6/F5 trùng manual, parse mặc định, frame rác/timeout, gói 90/9A/9D); GUI mock: đọc 6 trục, sửa → vàng, ghi → xanh, STOP ALL 6/6 xác nhận, chụp màn hình vừa 1411×945.
- Giới hạn: **chưa gửi lệnh tới driver thật** (không có `/dev/ttyUSB*`); layout byte chưa xác minh trên firmware thật; tốc độ RPM theo manual chỉ đúng ở MStep 16/32/64.
- Tiếp: user cắm adapter, chạy `dump`, đối chiếu màn hình driver.
- 2026-11-10 (sau): user cắm adapter (FT232R, `/dev/ttyUSB0`), chạy `dump` (chỉ đọc). 6/6 driver trả lời ở 115200, addr 1..6. 0x47 khớp manual (34 B). **0x48 thật 28 B (manual 27) và lệnh 3B trả 2 byte** → sửa `parse_status` nhận 27/28; d0..d24 đối chiếu từng byte với lệnh đơn F1/31/32/33/34/35/39/3A khớp. Kết quả lưu `data/mks_config/before_2026-11-10.json`.
- Cấu hình đọc được: tất cả Mode=2 CR_vFOC, MStep 16, Ma mặc định (1600/3200/1600/600/1600/800), Hold 50%, Dir CW, Stall protect chỉ J2 bật; HmTrig=1 + EndLimit=1 cho J1–J5 (J6 tắt), HmSpeed J1/J5=30 còn lại 60; En=0 (chưa enable), 3B = 2.
- 2026-11-10 (sau): user đổi J2 sang SR_vFOC bằng tool → màn hình "Wrong" (stall protect). Đọc: mode=5, 3E=01 (xác nhận offset protect d26 trong 0x48), En=0, encoder −67884 counts (≈ −4.14 vòng motor, −1491°), error 0x39 = −212112 (≈ −1491°) → trục motor J2 đã quay ~4 vòng sau khi đổi mode (nghi tay J2 sụt do trọng lực hoặc driver tự enable). Chưa gửi lệnh 3D; khuyên đỡ tay rồi Restart/tắt-bật nguồn J2 thay vì Release (sợ tự kéo về đích cũ).
- 2026-11-10 (sau): J2 kêu ù sau khi user lắc. GUI chiếm cổng → script không đọc được (2 process cùng `/dev/ttyUSB0`). Sau khi đóng GUI, đọc: **cả 6 trục mode 5 SR_vFOC**, encoder đều 0 (đã khởi động lại); J1,J3–J6 En=1 (đang giữ, En active L); **J2 En=0, protect=1** (stall protect lại bật, chỉ J2 cấu hình protect=1), err 0.5°. Chưa gửi lệnh ghi/motion.
- 2026-11-10 (sau): adapter FT232R rớt USB ~6 lần/30 phút rồi bus im hẳn (0 byte, cả 6 trục) → user bỏ adapter, chuyển sang Teensy làm cầu USB↔RS485. Thêm sketch `tests/mks_passthrough/mks_passthrough/mks_passthrough.ino` (chuyển byte thuần USB↔`Serial5` 115200, không lệnh riêng; tool dùng `/dev/ttyACM0`). Máy chưa có `arduino-cli`/core Teensy → chưa compile, chưa flash (chờ user cho phép cài + nạp). J2 kêu ù chưa rõ nguyên nhân (cơ khí hay điện), chưa đo lại.
- 2026-11-10 13:3x: cài core teensy:avr 1.62.0 bằng arduino-cli trong AppImage IDE (`/home/tan/AppImages/arduino_ide.appimage`, giải nén vào scratchpad); sketch passthrough compile OK (Teensy 4.1, usb=serial). User tự cài udev rule + nạp. **Qua `/dev/ttyACM0` đọc đủ 6 trục ổn định** (100/100 reply, ~95 Hz poll), lưu `data/mks_config/via_teensy_2026-11-10.json`. Tất cả SR_vFOC, En=1; J2 Stall protect đã tắt (user).
- J2 kêu ù: encoder dao động liên tục −10..107 counts (~2.6° motor p-p, 119 lần đổi chiều/2 s, tần số > 45 Hz bị alias), err tới 2.4°; J1/J3 đứng yên tuyệt đối → vòng điều khiển J2 tự dao động (limit cycle). Nghi: rơ/lỏng cơ khí (khớp nối/puly trượt trên trục motor — trước đó encoder trôi 4 vòng) hoặc calib encoder sai. Chưa gửi lệnh ghi/motion.

### 2026-11-10 14:50 — Phần điều khiển robot mới (mk3, mock) từ Annin `ar4_ros_driver` + IK project cũ
- Yêu cầu: đọc điều khiển robot ở `/home/tan/project`, lấy repo Annin (main = Jazzy) làm gốc, chú ý mâu thuẫn độ dài J6 MDH↔URDF. User chốt: **mk3**, "động lực học" = **động học**, phase **chỉ mock**, TCP **chỉ `ee_link`**.
- Mâu thuẫn tìm được (so FK 500 tư thế): model MATLAB MDH cũ J6 = 36.25+47.75 = **84 mm** (URDF 41 mm → lệch 43 mm); `kinematics.yaml` MoveIt cũ đang load d4 = **222.64** (URDF 222.94 → lệch 0.30 mm); test roundtrip cũ chỉ kiểm default `.hpp` nên không bắt được. Upstream hardcode joint_6 0.041, không dùng `l6_length`; upstream mk3 thiếu mesh (26 file) và mk5 thiếu `Link_5/6_Col.STL`.
- Thêm: `src/annin_ar4_description` (copy upstream, chỉ mk3, mesh ar4_mk5 + 2 Col STL từ project cũ, joint_6 đọc `l6_length`, bỏ gripper/gazebo/ros2_control cũ), `src/annin_ar4_moveit_config` (bỏ gripper/servo/moveit.launch hardware; kinematics.yaml DH đúng; joint_limits 30°/s, 15°/s² mock; demo.launch dùng MksSystem mock, arg `use_rviz`; gtest `test_urdf_consistency`), `src/ar4_custom_ik_plugin` (copy, README mới), `src/ar4_hardware/urdf/ar4_mks.urdf.xacro`. Sửa `ar4_hardware`: bảng mock ±3 → ±3.2 rad (J4/J6 ±π), README; `physical_calibration.yaml` RS485 = Serial5 pin 21/20; `decisions.md` URDF/joints → PARTIAL.
- Kiểm tra: build Release 4 gói OK; `test_urdf_consistency` 3/3 (plugin FK vs URDF ≤ 0.01 mm, d4 222.64 bị bắt, IK roundtrip ≥ 95%); `ar4_hardware` 36/36; E2E headless `demo.launch.py use_rviz:=false`: /compute_fk → /compute_ik |dq| 4.4e-6 rad, MoveGroup plan+execute code 1, /joint_states tới đích ±0.001 rad.
- Giới hạn: không chạm phần cứng (J2 vẫn limit cycle). `move_group` segfault lúc tắt trong `rclcpp::Executor::~Executor` (sau khi chạy xong; chưa kiểm có xảy ra với KDL không). RViz chưa mở thử. 41 mm và mọi kích thước là CAD Annin, chưa đo.
- Sau đó: tên robot URDF cố định `ar4` (SRDF `name:=ar4`) vì `$(arg ar_model)` ở thẻ robot lỗi khi chạy xacro không truyền arg; 24/24 mesh `file://` tồn tại; chạy lại E2E PASS, consistency 3/3.
- Tiếp: user đo J6/khâu; quyết backend thật; TCP giác hút; scene (thùng, cam, portal).

### 2026-11-10 15:10 — Calib ChArUco bước 1–2 (camera + script, chưa dùng robot)
- Yêu cầu: làm bước 1 (bảng + intrinsics) và 2 (script hand-eye, thử offline); hỏi A4 có ổn không; bước 4 user nói J2 đã sửa config MKS, file ở `data/mks_config/rs485_mks_driver_10_11.json` (user ghi nhầm `tests/data`).
- Thêm `scripts/charuco_calib.py`: `board` (A4 ngang 300 dpi PNG + PDF đúng khổ, DICT_4X4_50 7×5, ô 36 mm, marker 27 mm), `capture` (xem live, SPACE lưu ảnh; `--robot` lưu thêm TF base_link→ee_link), `intrinsics` (→ yaml camera_info ROS, tên `rgb_camera`), `handeye` (eye-to-hand bằng `cv2.calibrateHandEye` PARK với ee_T_base, in lệnh static TF + độ phân tán ee→board), `selftest`. File bảng: `data/calib/charuco_a4_7x5_36mm.{png,pdf}`. Launch Astra thêm arg `color_info_url`.
- Lưu ý OpenCV 4.6: frame board y hướng xuống (ban đầu render tổng hợp sai → lệch 180 mm, đã sửa).
- Kiểm tra: `selftest` PASS trên ảnh render 1280×720 (fx 1000): intrinsics 15/15 view, rms 0.17 px, fx 1003.5; pose bảng 0.9 m lệch 1.1 mm; hand-eye 15 mẫu (nhiễu robot 0.5 mm) lệch 1.2 mm / 0.14°. PDF MediaBox 841.92×595.2 pt = A4. Chưa chạy `capture`/`intrinsics` với camera thật.
- Config MKS mới: cả 6 SR_vFOC, J2 ma 3000 hold 80%, endlimit tắt cả 6, J6 hmtrig Low. Không chứa tỉ số truyền/dấu/zero. Firmware cũ (bảng Annin "MK4-Camera", không chắc đúng mk3): motor rev/joint rev = 76.8, 30, 19.2, 56, 9.837 (J5 vít me, tuyến tính hóa), 14.
- **Quyết định user 2026-11-10: backend = codec MKS trên PC (plugin) + Teensy passthrough có an toàn tại chỗ** (Teensy theo dõi E-stop/limit/mất USB → tự gửi F7 tới 6 trục và chặn lệnh). Tỉ số truyền: user có số riêng cho mk3 (khác bảng cũ), chưa gửi.
- Tiếp: user in bảng, đo 1 ô, chụp ≥ 15 ảnh → `intrinsics`; user gửi tỉ số truyền → làm backend.

### 2026-11-10 16:00 — Backend MKS thật (PC codec + Teensy passthrough an toàn), homing bằng công tắc trên driver
- Yêu cầu: làm backend dựa trên config MKS đã lưu; user chọn homing = công tắc trên driver MKS (0x91) rồi về 0 như upstream; tỉ số truyền theo bảng Annin user gửi (76.8, 30, 19.2, 56, 9.837, 14; **J5 tuyến tính**: vít me 8 mm kéo đai trên puly r 12.525 mm — memory cũ ghi J5 phi tuyến là sai).
- Thêm `ar4_hardware/include/ar4_hardware/{mks_codec,mks_bus,serial_port}.hpp`, `config/mks_mk3.yaml`, `test/test_mks.cpp` (11 gtest, driver giả lập thời gian ảo), `scripts/mks_sim.py` (6 driver giả trên pty). Sửa `system.cpp/hpp` (backend `mks`: tham số bắt buộc, kiểm limit từng khớp trong write(), chờ homing ở configure), xacro (`backend:=mks`, `mks_config`, `port`), `demo.launch.py` (arg `backend`, `port`), firmware `tests/mks_passthrough` (E-stop pin 39, watchdog 250 ms sau lệnh motion, đóng cổng khi đang motion → F7 ×3 tới addr 1..6, khóa tới khi nhả E-stop + mở lại cổng), README, decisions.md (Protocols → PARTIAL).
- Thiết kế: kiểm config trước (SR_vFOC, Respond on, **Active off**, Hm_Mode limit sw, EndLimit off); homing từng khớp; chiều trục đo khi homing (median delta), dấu = sign(home)·approach; về 0 = |home_deg| theo chiều rời công tắc (không phụ thuộc dấu home_deg); F5 tốc độ feed-forward ×1.2, giới hạn max_rpm; dừng = F5 speed 0 acc 0.
- Lỗi tự bắt bằng test: setpoint đổi khi F5 đang chờ trả lời bị đánh dấu đã gửi → mất setpoint cuối; đã sửa (`in_flight_`).
- Kiểm tra: build OK không warning; `ar4_hardware` 48/48, moveit_config 4/4; E2E `demo.launch.py backend:=mks port:=<pty mks_sim>`: homing 6 khớp ~60 s, IK |dq| 4.4e-6, MoveGroup code 1, joint_states tới đích ±0.001 rad; tắt sim → fault 11 (driver), controller_manager tắt hardware + controller. Firmware passthrough compile OK (Teensy 4.1, arduino-cli trong AppImage giải nén ở scratchpad phiên khác), **chưa nạp**.
- Giới hạn: chưa chạy trên robot. Config hiện tại của driver có **Active = on** → backend sẽ từ chối tới khi user tắt Active (tool). Chưa xác minh: công tắc thật trên IN_1 từng driver, góc/dấu home so với RViz, J2/J3 dưới trọng lực khi homing, F7 có giữ trục không, thời gian vòng bus thật (ước ~20 ms/6 trục).
- Tiếp: user nạp firmware passthrough mới; tắt Active trên 6 driver; thử homing từng khớp có người canh E-stop (cần user cho phép chạy robot).
- 16:20 (sau review): homing dừng ngay khi kẹt trước công tắc (đứng yên 0.6 s mà axis ≠ 0) hoặc không chạy sau 1.5 s, hoặc đi < 1/4 vòng; test `HardStopBeforeSwitchHaltsQuickly` (12/12 pass). `mks_mk3.yaml`: home_timeout theo HmSpeed thật (J1 220 s, J2 20, J3 25, J4 170, J5 55, J6 25), max_rpm ≥ 1.3× tốc độ MoveIt 30°/s (500/200/150/400/100/100). Firmware: đóng cổng/watchdog chỉ trip nếu có lệnh motion trong 2 s gần nhất (chưa biết F7 giữ hay nhả trục); compile OK. E2E sim lại với J1 2.5 rad, J4 2.0, J6 2.5: PASS. mks_tool chỉ poll khi bật Live → jog phải bật Live.
- Thứ tự bring-up đề xuất cho user (cần user cho phép từng bước chạy thật): tắt Active 6 driver → bấm tay từng công tắc xem `io` đổi (xác nhận công tắc nối IN_1 driver, memory mục 3 vẫn ghi công tắc nối Teensy 26–32) → 1 khớp: 0x91 từ tool, axis cuối ≈ 0; thử F7 giữ hay nhả trục → nạp firmware mới → `backend:=mks` tốc độ thấp, tay trên E-stop.

### 2026-11-10 17:00 — Kiểm tra sai lệch bám + git init
- Yêu cầu user: git init, thêm following-error. User xác nhận: **robot không có phanh** (J2/J3 rơi nếu driver nhả trục / mất nguồn).
- Sửa: `protocol.hpp` thêm `Fault::following` (12, cuối enum); `mks_bus.hpp` khi đang stream mà |encoder − setpoint mới nhất| > `follow_rad` → khóa lỗi khớp đó (sample vẫn valid, tiếp tục đọc để xác nhận dừng) → Bridge thấy !measured → dừng tất cả; tham số bắt buộc `follow_deg` (0.5–45) trong `system.cpp`, xacro, `mks_mk3.yaml` (5° mọi khớp, chưa tinh chỉnh). Test `FollowingErrorLatchesAndStopIsStillConfirmed`.
- Kiểm tra: test_mks 13/13; `ar4_hardware` 50/50, moveit_config 4/4; E2E sim J1 2.5/J4 2.0/J6 2.5 rad ở 30°/s: PASS, 0 lỗi khóa (không báo nhầm).
- Git: `git init` (nhánh main), config user cục bộ repo `tan`/email tài khoản; commit `e21d4b8`. `.gitignore` thêm `graphify-out/`, `src/ros2_astra_camera/` (repo git riêng của orbbec, có thay đổi Jazzy chưa commit trong repo đó — chưa được lưu trong lịch sử repo chính).
- Tiếp: như checklist bring-up 16:20; đo độ trễ bám thật rồi hạ follow_deg.

### 2026-11-10 17:30 — Công tắc homing: NC trên IN_1, bắt buộc HmTrig High
- User xác nhận: cả 6 công tắc nối vào IN_1 của driver MKS, dạng NC (COM→IN_1, NC→EGND). Bình thường IN_1 = Low, khi chạm công tắc mạch hở → High. Vì vậy HmTrig phải = High. Suy luận này giả định IN_1 có pull-up, chưa đo.
- Config đã lưu `data/mks_config/rs485_mks_driver_10_11.json`: J1–J5 HmTrig High, **J6 Low (sai, cần sửa trên driver)**; Active vẫn bật ở cả 6 (cần tắt).
- Sửa: `mks_codec.hpp` thêm `cfg_hmtrig = 17`; `MksBus::check_config` từ chối nếu HmTrig ≠ High; test `ConfigPrecheckRejectsActiveReports` kiểm thêm thông báo J6; `scripts/mks_sim.py` trả HmTrig High; README.
- Kiểm tra: ar4_hardware 50/50 trên `ROS_DOMAIN_ID=77`. Trên domain mặc định có 12 lỗi giả ở các test JTC launch, do phiên RViz mock đang chạy cùng domain phát /joint_states. Lưu ý: chạy test với domain riêng khi demo đang mở.
- Tiếp: user sửa J6 HmTrig → High, tắt Active cả 6, đỡ tay máy, rồi (khi cho phép) thử 0x91 + F7 trên J6.

### 2026-11-11 — Tỉ số truyền: user xác nhận theo hãng; J5 cần đo
- User: tỉ số làm theo hãng, chỉ thay hộp số + motor (motor tương đương). J5 = NEMA17 + vít me lead 8 mm, kéo đai quấn quanh puly r 11.9 mm (đai 2.5). Bảng hãng: r hiệu dụng = 11.9 + 0.625 = 12.525 → 36.596°/vòng motor → 9.83711.
- Đai quấn trên puly thì góc tỉ lệ thẳng với hành trình vít, nên tỉ số là hằng số (không phải xấp xỉ tuyến tính như ghi trước đây). Phần chưa chắc là bán kính hiệu dụng: +0.625 = đai/4. Nếu 2.5 mm là độ dày đai thì lý thuyết thường là r + dày/2 = 13.15 → 10.328 (lệch ~5%, ~5° trên 105°). Chưa đo.
- Tiếp: đo J5 theo cách trong câu trả lời (đọc encoder 0x31 + đo góc, nhiều đoạn), nếu lệch thì sửa `ratio` J5 trong `config/mks_mk3.yaml`.

### 2026-11-11 — J5 bench: chiều F6 ngược nhãn HmDir
- J5 nằm trên công tắc; user dùng GUI F6 "Speed CCW" (bit 0x80) thì J5 rời công tắc, trong khi HmDir=CCW đi về công tắc. Dir=CW, chân DIR không nối. Ghi vào `src/ar4_hardware/docs/hardware_identification.md`.
- Backend không bị ảnh hưởng (F5 tọa độ, chiều đo lúc homing). Chưa rõ nguyên nhân (nhãn manual ngược hay tham số Dir áp lên lệnh serial); encoder TĂNG khi đi ra (user, F6 CCW). Dự kiến F4 +N cũng ra xa (chưa thử).

### 2026-11-11 — Script đo tỉ số J5
- Thêm `scripts/j5_ratio_test.py`: đọc mode J5 (cần 5), đi trước +90° motor, rồi 4 bước +360° motor (F4, 20 RPM). Mỗi bước chờ motor dừng (0x48: encoder tới đích ±2° motor, rpm 0 ba lần liên tiếp), user nhập góc thước đo, in tỉ số từng bước + tổng, so với 9.837 / 10.328. Ctrl-C, timeout hoặc cờ protect → F7 J5. Chặn tổng > 1800° motor; hỏi "yes" trước khi chạy thật.
- Kiểm tra: `--selftest` PASS (fake driver với tỉ số 9.837 và 10.328 cho ra đúng), `--mock` chạy hết. Chưa chạy trên driver thật.

### 2026-11-11 15:00 — Kết quả đo J5 (user, thước đo góc cơ, đọc tròn 5°)
- Encoder (° motor) / góc đọc: 89.6/100, 449.6/75, 809.6/40, 1169.6/0, 1529.6/−35. Góc 105° tại công tắc lấy theo manual, không đo.
- Bỏ điểm đầu: hồi quy 4 điểm còn lại cho tỉ số 9.73, sai lệch ±1.5° → **khớp 9.837 (giữ nguyên)**; 10.33 kém khớp hơn. Điểm đầu lệch ~5° (bước 1 chỉ 25°): có thể do đọc sai, hoặc độ rơ ~10° khớp khi đảo chiều rời công tắc. Chưa kiểm độ rơ.
- Encoder tăng thì góc trên thước giảm (từ 105 về −35). Chiều so với URDF/RViz chưa kiểm.

### 2026-11-11 — F7 giữ trục; EndLimit giữ tắt
- User thử trên bench (khớp đang thử J5): sau F7 (emergency stop) **trục vẫn giữ lực**, nên F7 trong firmware Teensy an toàn với tay máy không phanh (trừ khi mất nguồn). Khớp có trọng lực (J2/J3) chưa thử riêng.
- Tắt EndLimit thì lệnh Rel trong GUI đi qua công tắc mà không dừng. Vẫn giữ tắt vì manual 1.0.6 (mục 24, 5.4): EndLimit=1 thì goHome chạm công tắc sẽ **nhả trục**; ngoài ra chỉ chặn đầu left (IN_2 chỉ có trên 57D). Khi chạy ROS, khớp được chặn bằng giới hạn URDF, kiểm tra range trong plugin (±0.2 rad) và kiểm tra sai lệch bám. GUI không có giới hạn mềm.
- Ý tưởng chưa làm: backend đọc IN_1 khi stream, công tắc chạm sau homing thì báo lỗi (tốn thêm băng thông bus).
- J6 tạm bỏ qua theo yêu cầu user. Backend homing cả 6 khớp (`home_order` 123456) nên chưa chạy được `backend:=mks` cho tới khi J6 xong.

### 2026-11-11 — F7 giữ trục ở J2/J3; tạm bỏ qua J6 khi homing
- User thử F7 trên J3 và J2 (khớp có trọng lực): **driver giữ trục, không rơi**. Kết luận F7 an toàn cho tay máy không phanh (mất nguồn vẫn rơi).
- Yêu cầu: sửa code để bỏ qua J6 khi homing. Sửa `MksJoint::skip` (`mks_bus.hpp`): khớp bị bỏ qua không bị kiểm config, không được homing, PC không gửi frame nào tới nó (kể cả lúc halt). Báo ở joint 0, encoder giả bám theo lệnh (sample luôn valid, stop xác nhận ngay). `system.cpp`: `home_order` được thiếu khớp (mỗi khớp tối đa 1 lần), khớp không có trong đó được đánh skip + WARN. `config/mks_mk3.yaml` home_order "12345". README. Test mới `SkippedJointIsNeverAddressedAndMirrorsCommands`.
- Lưu ý: firmware Teensy vẫn gửi F7 tới cả 6 địa chỉ khi trip (vô hại). RViz cho thấy J6 chuyển động dù J6 thật đứng yên.
- Kiểm tra: ar4_hardware 51/51 (ROS_DOMAIN_ID=77). E2E giả lập (`mks_sim.py` + demo `backend:=mks`): homing J1–J5, J6 WARN SKIPPED, JTC goal J1 0.2 / J6 0.5 → SUCCEEDED, /joint_states J1 0.2000, J6 0.49999, không có fault.
- Tiếp: khi J6 sẵn sàng thì đổi home_order về "123456".

### 2026-11-11 — Dump cấu hình sau khi sửa (chỉ đọc)
- `data/mks_config/after_fix_2026-11-11.json`. J1–J5 đạt mọi điều kiện kiểm khi khởi động của backend: Mode 5, Respond 1, Active 0, HmTrig 1, Hm_Mode 0, EndLimit 0. J6 HmTrig 0 (đang bị bỏ qua). Stall protect 0 cả 6. HmSpeed J1/J3/J4/J5 = 30, J2/J6 = 60 RPM; HmDir J3/J6 = 0, còn lại 1. Tất cả en = 1, không có cờ protect.
- Thời gian homing xấu nhất ước tính (đi hết hành trình ở HmSpeed): J1 ~145 s (timeout 220), J4 ~112 s (170), J2 ~11 s (20), J3 ~15 s (25), J5 ~12 s (55). Đều đủ.

### 2026-11-11 — Nạp firmware Teensy (user cho phép)
- Nạp `tests/mks_passthrough` lên Teensy 4.1 (usb5/5-2) bằng arduino-cli của Arduino IDE AppImage (`/tmp/.mount_arduin*/resources/app/lib/backend/resources/arduino-cli`), FQBN teensy:avr:teensy41. Upload OK.
- Kiểm tra: `mks_rs485.py dump` qua /dev/ttyACM0 sau khi nạp đọc được cả 6 driver (chỉ đọc). Encoder không đổi so với dump trước, không có cờ protect. Chưa thử E-stop chân 39 và watchdog.

### 2026-11-11 — Chạy thật lần đầu: lỗi spawner + lỗi an toàn khi bắt đầu trên công tắc (đã sửa)
- User chạy `backend:=mks` trên robot: robot homing (user thấy J1 chạy) nhưng MoveIt không chạy được. Nguyên nhân: homing chặn controller_manager trong on_configure nhiều phút, 2 spawner tranh lock rồi hết lượt thử. Sửa `demo.launch.py`: gộp thành 1 spawner, `--controller-manager-timeout 900`. Kiểm bằng giả lập homing chậm (HM_RPM 7): controller bật sau 137 s, goal SUCCEEDED.
- User lo khớp nằm sẵn trên công tắc khi homing. Manual 5.4: khi công tắc đang đóng, driver tự lùi (ngược HmDir) tới khi công tắc mở rồi mới homing. **Lỗi thật ở code cũ:** đoạn lùi này làm phép đo chiều (median 15 delta cuối) có thể ra ngược, nên lệnh về 0 sẽ đi |home| VỀ PHÍA công tắc. Test mới xác nhận: code cũ cho sign ngược.
- Sửa `MksBus::home`: đọc IO 0x34 (bit0 IN_1) trước 0x91. Nếu khớp đang trên công tắc thì approach = −(chiều đoạn chuyển động đầu tiên). Nếu không thì chỉ chấp nhận đúng 1 đoạn một chiều (≥3 lần poll), có đảo chiều → halt. Fake trong test có mô hình lùi ra; `mks_sim.py` trả 0x34. Test `StartingOnTheSwitchKeepsTheRightDirection` (fail với code cũ, pass với code mới). ar4_hardware 52/52, E2E giả lập pass.
- Chưa kiểm trên robot: bit IN_1 của 0x34 có thật sự = 1 khi đang chạm công tắc NC; hành vi lùi của driver thật.

### 2026-11-11 — Chạy thật lần 2: J1 encoder về 0 chậm sau khi chạm công tắc
- Log: `J1: stalled before the switch (axis -112124)` → halt → ros2_control_node thoát (configure lỗi) → cổng USB đóng ngay sau frame motion → watchdog Teensy trip (F7, đèn sáng; không phải nút E-stop). User: J1 chạm công tắc, không lùi ra, encoder sau đó về 0 → driver đặt 0 trễ hơn 600 ms.
- Sửa `MksBus::home`: khi đứng yên ≥ 600 ms mà axis ≠ 0 thì đọc 0x34. Nếu IN_1 = 1 thì chờ tối đa 3.6 s để driver đặt 0; nếu không thì halt, có ghi axis và IN_1 vào thông báo.
- **Thay thế cách xử lý 17:xx (tin IN_1 để suy chiều):** nếu IN_1 = 1 trước khi homing thì từ chối (không gửi 0x91), báo user đẩy khớp ra bằng GUI. Lý do: ý nghĩa bit IN_1 chưa kiểm, đọc sai thì không được quyết định chiều. Phép đo chiều chỉ chấp nhận đúng 1 đoạn một chiều; poll rơi vào |axis| < 64 (reset ở công tắc) không tính là chuyển động.
- Test: `LateZeroOnTheSwitchIsAwaited` (zero trễ 1.5 s), `StartingOnTheSwitchIsRefusedWithoutMotion`. ar4_hardware 53/53, E2E giả lập pass.
- Chưa kiểm trên robot: bit0 của 0x34 = 1 khi công tắc NC đang bị chạm (nếu ngược: homing của mọi khớp sẽ bị từ chối ngay, hoặc lỗi "stopped before zeroed … IN_1 0", cả hai đều dừng an toàn).

### 2026-11-11 — Chạy thật lần 3: J1 tới công tắc, lỗi "direction changed"; IN_1 đã xác nhận
- Trước đó: bus mất (byte vọng méo, đèn TXD/RXD tắt). Nguyên nhân là module RS485 mất nguồn; user cắm lại thì dump đọc được 6/6.
- Lần 3 (Claude chạy theo yêu cầu user "chạy đi"): J1 homing khoảng 77 s, tới công tắc, rồi halt vì `direction changed while homing`. Đúng với finding #1 của bản review: khi dừng, servo lùi lại vài count.
- **IN_1 đã xác nhận trên robot:** J1 nằm trên công tắc (encoder 0) đọc 0x34 IN_1 = 1; J2–J5 không chạm công tắc đọc 0; J6 đọc 1 (chưa nối công tắc / hở).
- Sửa `home()`: cộng dồn quãng đi theo từng chiều (fwd/back), approach = chiều đi nhiều hơn; chỉ halt khi chiều ngược > 1/4 vòng. Log in ra +fwd/−back. Fake test thêm `overshoot` (lố 40 count rồi lùi về). `LateZeroOnTheSwitchIsAwaited` có overshoot: code cũ ra đúng lỗi của robot, code mới pass. ar4_hardware 53/53.
- Hiện J1 đang nằm trên công tắc. Lần chạy sau backend sẽ từ chối J1 cho tới khi user đẩy J1 ra bằng GUI.

### 2026-11-11 — Chạy thật lần 4: J1, J2 homing OK; J3 dừng ở mép công tắc
- Log: J1 at switch (+26 / −95131), về 0 (axis 594193); J2 at switch (+169 / −42180), về 0 (57344). J3 halt `stopped before the axis was zeroed (axis 35884, IN_1 0)`. Đọc lại sau đó: encoder J3 đã = 0 (driver đặt 0 trễ), user xác nhận J3 nằm trên công tắc, nhưng IN_1 J3 vẫn đọc 0 → J3 dừng ở mép điểm bật, công tắc nhả lại ngay.
- Sửa `home()`: đọc 0x34 ở mỗi lần poll, chốt `switch_seen`. Nếu công tắc đã từng được thấy thì chờ zero tối đa 3.6 s; nếu chưa thấy lần nào thì halt ngay (vẫn bảo vệ trường hợp kẹt trước công tắc). Test `SwitchThatOpensAgainBeforeTheLateZeroIsStillAwaited`: code cũ ra đúng lỗi J3, code mới pass. ar4_hardware 54/54, E2E giả lập pass.
- Gợi ý cơ khí: chỉnh công tắc J3 để nó bị ấn chắc hơn tại điểm dừng.
- Chưa kiểm: nếu công tắc J3 chỉ bị ấn < 20 ms thì vẫn có thể lọt qua giữa hai lần poll; khi đó vẫn halt an toàn.

### 2026-11-11 — Chạy thật lần 5: J1–J4 homing OK; J5 quá gần công tắc → cấu hình sign (kiểu Annin)
- Lần 5: J1 (+60/−592563), J2 (+197/−56922), J3 (+30319/−72, chờ zero trễ hoạt động), J4 (+194/−223610) đều chạm công tắc và về 0. J5 halt `homing ended after too little travel to trust` (bắt đầu cách công tắc < 1/4 vòng motor). Sau đó J5 nằm trên công tắc (IN_1 = 1).
- User nhớ Annin homing cả 6 khớp cùng lúc và tự bật ra khỏi công tắc. Đọc `/home/tan/project/.../annin_ar4_firmware/AR4_teensy/AR4_teensy.ino`: `calib_sequence '0012345'` = 1 nhóm (cả 6 khớp đồng thời); `moveLimitedAwayFromLimitSwitch` trước, sau khi chạm công tắc thì `moveAwayFromLimitSwitch`, rồi về `REST_MOTOR_STEPS` ("return to original position"), không về 0.
- Sửa: `sign` trong yaml giờ là nguồn chiều. J1 −1, J2 +1, J3 −1, J4 +1 (đo từ log homing thật), J5 +1 (bench: encoder tăng khi rời công tắc). Khi có sign: cho phép bắt đầu trên công tắc (driver tự lùi, manual 5.4) và bắt đầu gần công tắc. Chỉ đối chiếu với chiều đo khi chuyển động sạch (không bắt đầu trên công tắc, ≥ 1/4 vòng, chiều ngược ≤ 1/4 vòng). sign 0 giữ hành vi cũ (từ chối). `mks_sim.py` APPROACH đổi theo chiều thật. Test thêm 3 cái. ar4_hardware 57/57, E2E giả lập pass, log có "(configured)".
- Chưa làm (chờ user quyết): homing đồng thời; sau homing về 0 hay lùi nhẹ rồi đứng yên.

### 2026-11-12 — Chụp mẫu point cloud thùng (Astra depth)
- Yêu cầu: mở cam 3D, chụp mẫu point cloud dưới thùng. Chạy `scripts/start_camera.sh` (mặc định, `enable_point_cloud` True, không đăng ký depth↔màu).
- Mới: `scripts/capture_cloud.py <out.ply>` lưu 1 frame `/camera/depth/points` ra PLY ASCII (chỉ điểm hợp lệ, m, `camera_depth_optical_frame`).
- Kết quả: `data/clouds/bin_sample_2026-11-12.ply`, 197936/307200 điểm hợp lệ, z 0.615–0.843 m (median 0.783). Ảnh chiếu cho thấy thùng + vài vật bên trong (cao hơn đáy ~2–5 cm); vùng trống lớn vẫn còn (không có depth).
- Chưa: cloud chỉ có 1 frame, không lọc ROI, không màu; cam vẫn ở vị trí tạm.

### 2026-11-12 — Cắt cloud theo thùng + chụp màu/depth đã căn cho surface matching offline
- Yêu cầu: cắt cloud theo vùng thùng, chụp thêm mẫu, kèm ảnh màu để làm surface matching offline.
- `astra_pro_jazzy.launch.py`: thêm arg `depth_registration` (mặc định false, hành vi cũ không đổi). Chạy `scripts/start_camera.sh depth_registration:=true` (màu 640×480). **Đã kiểm bằng overlay cạnh depth lên ảnh màu: registration phần cứng khớp tốt** (cạnh hộp sữa/đáy thùng trùng). Lỗi driver: khi bật registration, `/camera/depth/camera_info` K = NaN (`getDepthCameraInfo` dùng `r_intr_p` khi `!isValidCameraParams`, máy không có tham số) → không dùng `/camera/depth/points` khi registration; chưa sửa driver.
- `scripts/capture_cloud.py` viết lại: Enter → `<out>/sample_NNN/{color.png, depth.png (uint16 mm, full), cloud.ply (XYZRGB m, ROI), info.json}`; tự chiếu lại depth bằng K của `/camera/rgb/camera_info` (mặc định driver f 570.34, c 319.5/239.5, **chưa calib**). ROI mặc định `250 100 265 270` (pixel 640×480 đã căn, đo từ ảnh 2026-11-12). `--selftest` PASS.
- Mẫu: `data/clouds/bin_2026-11-12/sample_000` (41402 điểm, đáy z 0.783 m, 4 hộp sữa). Kiểm kích thước: 1 hộp tách riêng đo 123×40 mm (model 120×45), cụm khác cao 34 mm so với đáy (model dày 30) → tỉ lệ đúng cỡ vài mm.
- `data/clouds/bin_sample_2026-11-12.ply` (lần trước) là cloud **chưa căn**, frame depth, không ghép được với ảnh màu.
- Tiếp: user xếp lại hộp rồi chạy script để thêm mẫu; calib intrinsics màu 640×480 (charuco) để thay K mặc định. Camera đang chạy nền với registration.

### 2026-11-12 — Sửa homing sau review + MoveIt chỉ mở sau homing; về cuối: lùi 3° rồi đứng yên
- Review `e21d4b8..HEAD`: khi J1–J5 có `sign`, các kiểm tra cũ bị tắt (chấp nhận zero khi chưa thấy công tắc, chấp nhận đảo chiều, đi |home| về 0 không phát hiện kẹt, joint bắt đầu trên công tắc kẹt chỗ khác vẫn bị đẩy 3.6 s); spawner 900 s ≈ ngân sách homing.
- User: model MoveIt không theo robot cả trong lúc homing lẫn trước đó, có warn khi mở (không nhớ nội dung). Chưa chạy robot sau `bee022b`. **User chốt: sau công tắc lùi nhẹ rồi đứng yên** (không về joint 0).
- Đổi `mks_bus.hpp::home()`: zero chỉ chấp nhận khi IN_1 có cạnh lên trong lần homing này hoặc axis đã rời ±64 rồi về 0 (reset của driver); `switch_seen` theo cạnh lên (bắt đầu trên công tắc không tính); chờ zero trễ chỉ khi đã thấy công tắc hoặc IN_1 đang = 1; đảo chiều > 1/4 vòng mà không bắt đầu trên công tắc → halt kể cả có sign; đối chiếu sign khi đo được. Sau công tắc: F5 tới `-approach*3°` (`MksBus::backoff_rad`) + phát hiện kẹt 600 ms. `system.cpp`: ngân sách configure bỏ joint skip. `demo.launch.py`: timeout spawner 1800, move_group/RViz chỉ start khi spawner exit 0 (OnProcessExit). README, comment yaml. Test: fake thêm `wrong_way`, `in1_blind`, hard_stop khi lùi; 5 test mới + sửa 2 test kỳ vọng vị trí.
- Kiểm tra: build OK; `test_mks` 25/25; 4 test an toàn mới fail trên header cũ (đã khôi phục). `colcon test` ar4_hardware + moveit_config 0 lỗi (ROS_DOMAIN_ID=77). E2E `mks_sim.py` + `backend:=mks`: homing J1–J5 "(configured)", move_group chỉ start sau spawner, không có warn "robot state"; /joint_states sau homing J1 167°, J2 −39°, J3 −86°, J4 −177°, J5 −102°, J6 0; goal JTC SUCCEEDED. Cổng sai → ros2_control_node chết, move_group không mở (spawner vẫn chờ tới khi Ctrl-C).
- Warn còn lại khi mở (vô hại): "visual geometry but no collision geometry" của URDF, "joint_6 SKIPPED", FIFO RT, octomap. RViz vẫn cho J6 chạy theo lệnh, J6 thật đứng yên.
- Bổ sung: `demo.launch.py` tự Shutdown khi ros2_control_node thoát (homing halt) — cổng sai: launch thoát sau 3 s, có thông báo. Test `StartOnTheSwitchAtAxisZeroStillHomes` (J5 nằm trên công tắc, axis 0, cạnh IN_1 bị lỡ). Sim: `/check_state_validity` tư thế sau homing valid=True, MoveGroup plan+execute SUCCEEDED. ar4_hardware 63/63, moveit_config 4/4, mock demo vẫn "You can start planning now".
- Giới hạn: 3° lùi và đồng bộ RViz ↔ robot thật sau homing **chưa kiểm trên robot** (chưa lần nào homing đủ J1–J5). Công tắc bị ấn < 1 poll + zero trễ → halt (an toàn). Rủi ro còn lại: joint xuất phát xa 0, đi qua 0 rồi kẹt trong ±64 count (~1/256 vòng motor) sẽ bị coi là đã zero — so RViz với robot ở lần chạy đầu để bắt. Chưa commit.
- Tiếp (khi user cho phép chạy): đỡ tay máy, `ros2 launch annin_ar4_moveit_config demo.launch.py backend:=mks 2>&1 | tee log/run_2026-11-12.log`; so RViz với robot, jog 5° từng khớp.

### 2026-11-12 — Chạy thật lần 6 (user "chạy"): J1, J2 tới công tắc; halt khi J2 lùi 3°
- Log `log/run_2026-11-12.log`. J1 at switch sau ~74 s (+65 / −587670, sign −1 khớp), lùi 3° OK. J2 at switch sau ~6 s (+107 / −48950, sign +1 khớp), lùi 3° dừng ở axis 4049/4096 → halt `stalled while backing off` (trọng lực, servo thiếu 47 count; ngưỡng 16 quá chặt). Launch tự Shutdown đúng như thiết kế.
- Sửa: khi đứng yên 600 ms mà cách đích ≤ 1/64 vòng (256 count) thì chấp nhận; xa hơn mới là kẹt. Fake thêm `sag`; test `LoadedJointSettlingShortOfTheBackOffIsAccepted`. ar4_hardware pass.
- User muốn J1 homing nhanh hơn: tốc độ là HmSpeed trên driver (J1 = 30 rpm), không nằm trong code; chưa đổi, chờ user chọn giá trị.
- Tiếp: chạy lại (J1, J2 đang cách công tắc 3°).

### 2026-11-12 — Chạy thật lần 7–8: J1–J5 tới công tắc; J5 từ chối F5 lùi ngay sau zero
- User chỉnh HmSpeed bằng GUI: J1 60, J2 40, J3 30, J4 60, J5 50 rpm (J2 40: hành trình đầy ~16.5 s, timeout 20 s, sát).
- Lần 7 (`log/run_2026-11-12b.log`): `J1: no reply to config read 0x47` ngay sau khi mở cổng (sau khi dùng GUI); dump ngay sau đó đọc được 6/6, chạy lại thì qua. Nguyên nhân chưa rõ (1 lần).
- Lần 8 (`run_2026-11-12c.log`): J1 (+42/−350096, ~98° khớp dù lần trước đứng cách công tắc 3° — hỏi user có xoay bằng GUI không), J2 (+224/−44513) lùi OK nhờ ngưỡng 1/64 vòng, J3 (+55544/−96), J4 (+33/−475705, ~186°), J5 bắt đầu trên công tắc: driver lùi +9771 rồi về −9512, zero OK. Sau đó F5 lùi của J5 bị từ chối (không rõ status 0 hay không trả lời) → halt, launch tự tắt. Dump sau đó: J1–J4 ở vị trí lùi 3°, J5 axis −1, không có cờ protect.
- Sửa: F5 lùi thử lại tối đa 10 lần cách 100 ms, log status/no reply. Fake `busy_ms`; test `BackOffRefusedRightAfterTheZeroIsRetried`. ar4_hardware 65/65.
- Xác nhận trên robot: sign J1–J5 trong yaml khớp chiều đo; nhánh bắt đầu trên công tắc của J5 hoạt động.

### 2026-11-12 — Chạy thật lần 9: J1–J4 OK hoàn toàn; J5 từ chối F5 (status 0) liên tục
- HmSpeed (user chỉnh lại): J1 60, J2 30, J3 60, J4 90, J5 60. `mks_mk3.yaml` J2 home_timeout_s 20 → 35 (hành trình đầy ~22 s ở 30 rpm).
- `log/run_2026-11-12d.log`: J1 (−10802), J2 (−3678), J3 (+2877), J4 (−7757) đi đúng ≈ 3° từ vị trí lùi lần trước → homing lặp lại tốt; lùi 3° OK cả 4. J5 từ trên công tắc: lùi +8874, về −8483, zero OK; F5 lùi (axis 1343, 60 rpm, acc 200) bị **status 0 cả 10 lần** trong 1 s → halt.
- Không phải "bận sau zero". Giả thuyết: firmware J5 cũ (changelog V1.0.5 sửa F4/F5) hoặc J5 từ chối F5 vì lý do khác. F5 chưa từng được thử trên J5 (bench J5 chỉ dùng F4). Nếu J5 không chạy F5 thì streaming JTC của J5 cũng sẽ lỗi.
- Tiếp: user xem Menu → About trên màn hình J5 so với J1; hoặc thử F5 nhỏ trên J5 bằng GUI.
- 2026-11-12 (sau lần 9): code/Teensy không có điều kiện riêng nào giữ J5 (frame F5 chung, passthrough trong suốt). User xác nhận **F5 bằng tay (GUI "Abs ° (F5)") trên J5 chạy bình thường** → bỏ giả thuyết firmware; lỗi là trạng thái driver sau homing bắt đầu trên công tắc. Sửa: sau zero đọc 0xF1 (manual 6.2: 1 stop, 5 homing), chờ = 1 (tối đa 10 s, log status) rồi mới F5 lùi; giữ 10 lần thử lại. Fake trả F1, `mks_sim.py` trả F1. Test `BackOffWaitsUntilTheDriverHasFinishedHoming`. ar4_hardware 65/65, E2E sim OK. Chưa chạy robot với bản này.

### 2026-11-12 — Chạy thật lần 10: **homing J1–J5 xong, MoveIt sẵn sàng trên robot thật**
- Teensy đổi tên thành `/dev/ttyACM1` (GUI còn giữ cổng ở lần 9b → `cannot open`); chạy với `port:=/dev/ttyACM1`. Log `log/run_2026-11-12f.log`.
- J1–J5 tới công tắc, đúng chiều sign. **J3 và J5 báo 0xF1 = 5 (homing) sau khi axis đã về 0**, chờ ~1 s về 1 rồi F5 lùi được → xác nhận nguyên nhân J5 bị status 0 lần 8–9. J5 lần này không bắt đầu trên công tắc (user đã F5 tay ra xa).
- Spawner bật JSB + JTC, move_group/RViz chỉ mở sau đó. `/joint_states` sau homing: J1 167.01°, J2 −39.01°, J3 −86.01°, J4 −176.99°, J5 −101.96°, J6 0 (skip). Không có fault. Lỗi còn lại vô hại: octomap không có sensor, RViz `/recognize_objects`.
- Chưa kiểm: tư thế RViz so với robot thật, jog từng khớp qua MoveIt (chiều), streaming JTC trên robot.

### 2026-11-12 — RViz lệch J1/J3 sau homing: home_deg lấy sai từ joint_offsets
- User (ảnh RViz): ngay sau homing J1, J3 (có thể J4/J5) trên RViz nằm ở đầu hành trình ngược robot thật; robot là mk4 công tắc cơ (mesh mk5 hiển thị chỉ khác hình, Annin cũng dùng mk5 mesh cho mk3/mk4).
- Nguyên nhân: `home_deg` trong `mks_mk3.yaml` chép thẳng `joint_offsets` Annin, nhưng góc tại công tắc trong Annin = range·ENC_MAX_AT_ANGLE_MIN·ENC_DIR + offset (`AR4_teensy.ino`: ENC_MAX_AT_ANGLE_MIN {1,0,1,0,0,1}, ENC_DIR {−1,1,1,1,1,1}) → **J1 −170, J2 −42, J3 +52, J4 −180, J5 −105, J6 +180**. J1/J3 sai đầu; J4/J5 đúng theo Annin (user chưa chắc vì J3 ngược).
- Sửa yaml: J1 home −170 sign +1, J3 home +52 sign +1 (sign = approach·sign(home), chiều motor không đổi), J6 home +180 (skip). Comment yaml ghi cách tính.
- Kiểm: sim E2E sau homing J1 −167°, J2 −39°, J3 +49°, J4 −177°, J5 −102°; không lỗi sign. Chưa chạy robot với yaml mới (launch robot đang chạy vẫn dùng yaml cũ).
- Tiếp: tắt launch đang chạy, chạy lại, user so RViz ↔ robot (đặc biệt J4/J5), rồi jog 5° từng khớp.
- Lần 11 (`log/run_2026-11-12g.log`, yaml mới): homing J1–J5 OK; /joint_states J1 −167.01, J2 −39.01, J3 +49.01, J4 −176.99, J5 −101.97. User Plan & Execute trong RViz → ~1.5 s sau `MKS worker latched fault 8` (= stale: Bridge::measured() false — bất kỳ trục nào invalid/fault (driver miss hoặc following)/cũ > 100 ms), hardware + controllers bị deactivate, goal ABORTED. Không rõ trục/nguyên nhân: thêm log từng trục (valid, fault, age, encoder, target) khi worker latch fault (`system.cpp`, `MksBus::target()`). Build OK, test_mks 28/28. Cần chạy lại để xem.
- Lần 12 (`log/run_2026-11-12h.log`): user xác nhận **RViz đã khớp robot thật, J1–J5 chạy đúng chiều**. Plan lớn (J4 ~100°, J1 ~44°, MoveIt 30°/s, 15°/s²) → fault 8; log mới: **J4 fault 12 (following), trễ 13300 count = 5.2° > follow 5°**, J1 trễ 1.8°, khác < 0.2°. Tại 30°/s J4 cần ~280 rpm motor (Servo28D, 600 mA, ratio 56). Nguyên nhân trễ chưa rõ (thiếu mô-men ở tốc độ cao / feed-forward rpm ×1.2 chỉ bù 20% / chu kỳ bus). Cột age trong log sai đồng hồ → đổi sang `port->now()` (chưa build, chờ tắt launch).
- Tiếp: thử lại với Velocity Scaling RViz 0.3–0.5; nếu J4 bám tốt thì hạ max_velocity J4 trong joint_limits.yaml hoặc tăng margin feed-forward.
- Lần 13 (`log/run_2026-11-12i.log`, **user chưa giảm scaling: velocity/accel 1.00**): vẫn fault, **J1 following 5.2°**, J4 cũng ~5.3°. Quãng đi thực/lệnh: J1, J4 ~66%, J2/J3/J5 ~90% → trễ lớn hơn ở khớp có rpm motor cao. Giải thích: F5 là lệnh tới-đích-rồi-dừng nên driver luôn giảm tốc về target streamed; trễ ≈ quãng phanh theo `acc`. Sửa yaml `acc` J1–J5 200 → 250 (1 rpm/0.3 ms). Chưa kiểm trên robot.
- Lần 14 (`log/run_2026-11-12j.log`, acc 250, scaling 1.00): **quỹ đạo MoveIt đầu tiên SUCCEEDED trên robot thật**, không fault. Ủng hộ giải thích trễ do acc (1 lần thử; chưa đo độ trễ thực khi chạy).

### 2026-11-12 — Stream F5 có đích đi trước (bớt giật)
- User: chạy OK nhưng robot giật; hỏi encoder có đúng không. Trả lời: /joint_states (từ encoder) khớp lệnh; sai lệch tư thế (nếu có) là do home_deg/tỉ số so với robot thật — chờ user đo góc từng khớp ở tư thế 0.
- Đổi `MksBus::command()`: F5 target = lệnh + v|v|/(2A) (A từ `acc`: 16384/60/((256−acc)·50 µs) counts/s²; cap 20° khớp) để driver không phanh mỗi bước; following/diagnostic/joint skip dùng `cmd_` (lệnh gốc, không lead); `target()` trả cmd_. rpm = max(1.2·|v|, |lệnh − encoder|/0.25 s) — sửa lỗi cũ: khi lệnh đứng yên rpm bị kẹp 1 rpm nên khớp lố/trễ bò về rất chậm.
- Test: `StreamsSetpointsAndReadsAllAxes` giữ lệnh cuối 40 chu kỳ (như JTC); mới `StreamedTargetLeadsByTheStoppingDistance`. ar4_hardware 66/66; sim E2E MoveGroup về 0 ở scaling 1.0 SUCCEEDED, không fault.
- Chưa kiểm trên robot. Fake không mô hình gia tốc nên chưa chứng minh bớt giật; lead đúng khi gia tốc quỹ đạo ≤ A (MoveIt 15°/s² ≪ A ở acc 250). Có thể hạ acc sau khi thấy bớt giật.

### 2026-11-12 — Calibration công tắc theo robot thật + dời giới hạn khớp
- User: robot thật đúng tư thế 0 khi MoveIt lệnh J2 −9°, J3 −5°, J4 +21° (J1, J5 0) → công tắc thật lệch so với Annin. Lo không qua đồ án; trả lời: đây là calibration offset bình thường (Annin cũng có).
- Đổi: `mks_mk3.yaml` home_deg J2 −33, J3 57, J4 −201. `annin_ar4_description/config/mk3.yaml` giới hạn = công tắc ±2°, đầu kia = công tắc + hành trình Annin (J2 132, J3 141, J4 360°), kẹp trong giá trị Annin: J2 [−31, 90], J3 [−84, 55], J4 [−199, 159]. SRDF "upright" J3 −90° → −83° (đã nằm ngoài giới hạn từ trước). Bảng mock ±3.2 → ±3.6 rad (cùng tỉ lệ 1000 count/rad).
- Kiểm: build 4 gói; ar4_hardware 66/66, moveit_config 4/4 (ik plugin 0 test được build). Sim: sau homing [-167, -30, 54, -198, -102, 0]°, MoveGroup về home SUCCEEDED.
- Giả định chưa kiểm: hành trình thật mỗi khớp = Annin (đầu xa của giới hạn chưa đo); số đo của user bằng mắt. Chưa chạy robot với bản này. Còn dở: giảm giật (đề xuất A lọc vận tốc lead + acc 230, B đọc encoder cách chu kỳ, C baud 256000) — user chưa chọn.
- Lần 15 (`run_2026-11-12l.log`, cấu hình calibration): `J1: encoder lost while homing` → sau đó J2 không trả lời (driver J2 mất nguồn/tắt; user bật lại), rồi cả bus im: Teensy latched (E-stop), cắm lại USB vào bootloader HalfKay (nút?), cắm lại lần 2 chạy firmware → `/dev/ttyACM0`, dump 6/6 OK, encoder 0 (driver mất nguồn).
- Lần 16 (`run_2026-11-12m.log`, ttyACM0): homing J1–J5 OK (J3 bắt đầu trên công tắc, +9988/−13415), MoveIt sẵn sàng.
- Calibration lần 2 (user, tư thế 0 cần J2 −2, J3 −4, J4 −13°): home_deg J2 −31, J3 61, J4 −188; giới hạn J2 [−29, 90], J3 [−80, 59], J4 [−186, 172]; SRDF upright J3 −79°.
- Giảm giật hướng A: lead dùng vận tốc lọc thông thấp τ 0.1 s (`vf_`), acc J1–J5 250 → 230. Test `LeadIgnoresCommandSpeedNoise`. ar4_hardware 67/67, moveit_config 4/4. Chưa chạy robot với bản này (launch đang chạy dùng bản cũ). Còn B (đọc encoder cách chu kỳ), C (baud) nếu A chưa đủ.
- Lần 17 (`run_2026-11-12n.log`, calibration 2 + lead lọc + acc 230): homing OK, tư thế nghỉ [-167,-28,58,-185,-102]°, 1 quỹ đạo SUCCEEDED. Sau đó lúc đứng yên: fault 8 (stale) do J1 fault 11 (driver = mất 2 phản hồi 0x31 liên tiếp); các trục khác encoder≈target. J1 mất phản hồi lần thứ 3 trong ngày (0x47 sau GUI; "encoder lost while homing" lần 15; lần này) → nghi dây/đầu nối RS485 tại J1 hoặc nhiễu. Cột "age" trong log chẩn đoán vẫn sai (~12.6e6 ms) — chưa sửa.
- B (user: "vị trí liên tục, cái khác khi cần mới đọc"): `MksBus::tick` bỏ đọc 0x31 sau F5 nếu mẫu encoder trục đó < 40 ms (`read_every_ms`), trừ khi đang dừng; trục đứng yên vẫn đọc mỗi vòng. Test `StreamingSendsSetpointsMoreOftenThanReadsAndStaysFresh` (fail khi tắt: 43 F5 / 43 đọc). ar4_hardware 68/68.
- `scripts/mks_sim.py` thêm ramp gia tốc F5 (theo byte acc): sim cũ không có gia tốc nên chạy vượt tới đích lead → fault following giả ở acc 230. Sim E2E 3 quỹ đạo J1/J4 ±0.5 rad SUCCEEDED, không fault. Chưa chạy robot với A+B.
- Lần 18 (`run_2026-11-12o.log`, A+B): user "dừng" khi J1 đang homing (0x91 gửi, chưa tới công tắc). SIGINT không cắt được homing (on_configure chặn), node bị SIGKILL sau 15 s. Teensy chỉ trip khi đóng cổng trong 2 s sau lệnh chuyển động → không trip; driver J1 có thể vẫn tự chạy tới công tắc rồi dừng. Hạn chế: Ctrl+C không dừng homing — dừng ngay phải bấm E-stop. Chưa sửa (đề xuất: home() kiểm cờ shutdown + F5 speed 0; Teensy coi 0x91 là chuyển động kéo dài tới khi đóng cổng).
- Lần 19 (`run_2026-11-12p.log`, A+B, HmSpeed user 180/30/60/240/60/60): J1–J4 OK (đều bắt đầu sát công tắc), J5 halt "driver not stopped 10 s after the zero (0xF1 = 3)": F1 5 → 3 (giảm tốc) > 9 s; dump sau đó J5 axis 0, đứng yên, không protected. Sửa: chờ F1=1 tối đa 30 s (chỉ poll, không ra lệnh); test cập nhật (busy 12 s vẫn qua, 60 s halt). test_mks 31/31. Chưa rõ vì sao driver J5 giữ status 3 lâu.
- Lần 20 (`run_2026-11-12q.log`, A+B, chờ 30 s): homing OK (J5 không chờ lâu). Quỹ đạo đầu ABORTED: J1 following, encoder VƯỢT lệnh 17823 count (5.1°), J4 trễ 1.4°. Kết luận: với acc 230, lead v²/2A lớn hơn quãng phanh thật → motor chạy trước lệnh (lần 17 acc 230 một quỹ đạo qua, lần này không). Trả acc J1–J5 về 250 (lần 11: lead + 250 chạy ổn). Giữ A (lọc vận tốc) + B. Chưa chạy robot với acc 250 + A + B.
- Lần 21 (`run_2026-11-12r.log`, acc 250 + A + B): homing OK, nhiều quỹ đạo SUCCEEDED, không fault. User: vẫn "rung đều liên tục khi khớp đang quay". Ghi controller_state 90 s: sai số bám J1 −0.8 (max 1.8)°, J2 +0.3, J3 ±2.3, J4 +1.1 (max 2.6), J5 +0.6°; feedback cập nhật ~67 ms (B) nên không đo được rung > ~7 Hz. Bước tiếp: thử 1 khớp bằng GUI một lệnh F5 dài (driver tự lập profile) — nếu vẫn rung → driver/cơ khí, không phải streaming.
- Kết thúc phiên 2026-11-12 (user "nghỉ"): launch tắt sạch. Cấu hình hiện tại: calibration lần 2, acc 250, A + B, chờ homing 30 s, HmSpeed 180/30/60/240/60/60. Còn mở: rung đều khi quay (chờ phép thử GUI 1 lệnh F5 để tách streaming vs driver/cơ khí); J1 thỉnh thoảng mất phản hồi (kiểm dây/120 Ω); Ctrl+C không dừng homing; cột age log sai; J6 skip; chưa commit.
