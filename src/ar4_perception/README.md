# ar4_perception

Pipeline: **obtain frame → cut ROI → pre-processing → detection → PPF (next) → …**

| Stage | Where | Status |
|---|---|---|
| Obtain frame | `sift_detector_node` subscribes `/camera/rgb/image_raw` (SensorDataQoS) | done |
| Cut ROI | `SiftDetector::detect`, `roi_px` [x, y, w, h] in the 1280×720 color frame | done (bin measured 2026-10-22, temporary camera spot) |
| Pre-processing | background subtraction vs. empty-bin frame (Lab diff → threshold → open/close → dilate, background black), gray + CLAHE | done |
| Detection | SIFT in the mask → FLANN + Lowe ratio → RANSAC homography per face → checks → best face | done |
| PPF | bbox → crop depth cloud → `preprocess()` (validate, ROI box, voxel, SOR) → PPF + ICP | not implemented; needs depth↔color alignment |

`input_validator` and `preprocessor` are libraries only (cloud validation; ROI box → VoxelGrid → SOR, PCL),
kept for the PPF stage. Their standalone nodes/launches were removed on 2026-10-22. Real-camera tuning from 2026-10-09: SOR stddev 2.0 (1.0 removed
~9 % of valid points), voxel 3 mm, VoxelGrid before SOR (SOR on a full frame took ~720 ms).

## Run

```bash
scripts/start_camera.sh color_width:=1280 color_height:=720 color_fps:=10 uvc_camera_format:=yuyv   # terminal 1
python3 scripts/capture_template.py   # 1-6 = face templates -> models/milk, b = empty bin -> data/sift_background.png
ros2 launch ar4_perception sift_detection.launch.py background_path:=$PWD/data/sift_background.png
ros2 run rqt_image_view rqt_image_view /perception/sift_debug
```

- Output `/perception/sift_detections` (`vision_msgs/Detection2DArray`, pixel units): bbox center, `theta` =
  template top edge direction, size = projected edge lengths, `class_id` = face, `score` = RANSAC inliers.
  Empty array when nothing passes. `/perception/sift_debug`: ROI with black background + quad (red = top edge).
- Object: Vinamilk box, six templates in `models/milk` (front/back printed differently).
- Re-measure `roi_px` and re-capture the background whenever the camera or bin moves; lock UVC auto
  exposure / white balance (`set_uvc_auto_exposure`, `set_uvc_auto_white_balance`) before capturing.
- Measured 2026-10-22 with ROI on the bin: ~80–110 ms/frame (whole 1280×720 frame: ~200–280 ms).
- Shadow removal (2026-10-23): pixels darker than the background (L ratio `shadow_min_ratio`–`shadow_max_ratio`)
  with the same color (|Δa|,|Δb| ≤ `shadow_max_ab`) are background. Thresholds are guesses until tested live;
  dark-enough white box parts can be cut too. Depth-based subtraction is still planned after the camera
  is mounted (needs depth↔color alignment, `depth_registration: False` today).
- `upscale: 2` (2026-10-23): box is ~60×160 px, long_a failed (14 inliers < 20); ×2 → live long_a 37–45 inliers,
  ~185–220 ms/frame (was ~90 ms).
- `max_objects: 2` (2026-10-23): best box first, its keypoints (+30% of its shorter edge) are dropped, search again.
  Debug view: yellow = all keypoints, one color per box, label `#n face inliers`.
- End faces (2026-12-14): end_a/end_b removed from `faces`, so they are not detected; templates and face table kept.
  History, 2026-11-01: `face_min_inliers` (parallel to `faces`) gave ends 10, others 20 (end false matches
  ≤ 5 inliers on one frame without ends). `stretch_to_front` (teacher's request) resizes the end templates to the
  front template size before SIFT and maps keypoints back. Offline it hurt end_a (synthetic: 48 → 25 ratio
  matches, 16–17 → 6–10 inliers) and helped end_b slightly (0–4 → 5); `[]` turns it off. Not tested live yet.
- `set_uvc_auto_exposure false` returned `success=False, message='Pipe'` on 2026-10-23; white balance locked OK.

## Test

```bash
colcon build --packages-select ar4_perception
ROS_DOMAIN_ID=173 colcon test --packages-select ar4_perception --event-handlers console_direct+
colcon test-result --test-result-base build/ar4_perception --verbose
```

`test_sift_detector` builds synthetic scenes from the templates in `models/milk`; `test_input_validator` and
`test_preprocessor` cover the cloud libraries. Synthetic tests do not establish camera accuracy.
