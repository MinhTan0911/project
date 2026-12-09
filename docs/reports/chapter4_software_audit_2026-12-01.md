# Chapter 4 (Software) — codebase audit, AR4 bin picking

Audited 2026-12-01 against the live machine and `/home/tan/f_project` (the working tree, including uncommitted files).
Every claim cites a file. **"NOT IMPLEMENTED"** means a full-tree search of the active code found nothing.
Nothing was run on the robot or the camera for this audit.

## 0. Corrections to the assumptions in the prompt (read first)

| Assumption | What the code actually does |
|---|---|
| Vacuum gripper, pump and solenoid timing, a pick-and-place state machine | **NOT IMPLEMENTED.** No code anywhere mentions vacuum, pump or solenoid, and no task node exists. `suction_diameter_m: 0.020` is marked "placeholder" (`src/ar4_perception/config/pipeline.yaml:34`). No node subscribes to `/ar4_pipeline/pick_pose`. |
| The Teensy converts joint angles to motor commands | **No.** The Teensy is a byte passthrough between USB and RS485, plus an E-stop/watchdog (`tests/mks_passthrough/mks_passthrough/mks_passthrough.ino:1-11`). The PC builds every MKS packet. |
| A custom PC↔Teensy serial protocol | **No custom protocol on the wire.** Raw MKS `FA…`/`FB…` frames travel over USB CDC. The 128-byte CRC32 frame protocol (`src/ar4_hardware/include/ar4_hardware/protocol.hpp`, `bridge.hpp`) runs **inside the PC process** as a supervision layer and never goes over USB. |
| Hand-eye calibration gives the camera→robot transform | **No.** The active transform comes from a ChArUco board on the bin floor, the bin rim edges and the bin pose taken from the URDF (`data/calib/camera_world.yaml:15-17`). Hand-eye code exists, but its results are rejected (§4). |
| A J5 lead-screw lookup or nonlinear formula | **Linear in the active code:** a constant ratio of 9.837111997 = 2π·12.525/8 (`src/ar4_hardware/config/mks_mk3.yaml:9,49`). The table-capable `Conversion` class gets only 2 points (`src/ar4_hardware/src/system.cpp:307-313`). |
| A pick-and-place loop driven by MoveIt | MoveIt 2 plans and executes, but **motion is only commanded by hand in the RViz MotionPlanning panel** (Plan → Execute; `VAN_HANH.md:129`). No code calls MoveGroupInterface or computes a Cartesian path. |
| Open3D or SciPy in perception | Not used. Perception is C++ with OpenCV 4.6 and PCL 1.14. SciPy appears only in a gitignored calibration scratch script. |
| Limit switches on Teensy pins | No. Switches are wired to each MKS driver's `IN_1`, and homing uses the MKS `0x91` command (`mks_passthrough.ino:11`, `mks_bus.hpp:80-99`). |

> ⚠ **Reproducibility risk:** the whole active perception pipeline is **untracked in git**: `src/ar4_perception/core/`, `ros/`, `config/pipeline.yaml`, `launch/pipeline.launch.py`, the PLY model `models/milk_box_180_color/` and `data/calib/camera_world.yaml` (`git status`, 2026-12-01). Git `HEAD` still holds the older SIFT-only version.

---

## 1. System environment and architecture

### 1.1 Environment (checked on this machine)
| Item | Value | Source |
|---|---|---|
| OS | Ubuntu 24.04.5 LTS (Noble), kernel 6.8.0-151 | `/etc/os-release`, `uname -r` |
| ROS 2 | **Jazzy** (`$ROS_DISTRO=jazzy`) | env |
| C++ | g++ 13.3.0, C++17, CMake 3.28.3 | `g++ --version`; AGENTS.md |
| Python | 3.12.3 | `python3 --version` |
| MoveIt 2 | 2.12.4 (`ros-jazzy-moveit`, `moveit-ros-move-group`) | dpkg |
| ros2_control | 4.48.1 (controller_manager, hardware_interface); ros2_controllers 4.42.1 | dpkg |
| OpenCV | 4.6.0 (C++ `libopencv-dev`, Python `cv2`) | dpkg, `pkg-config` |
| PCL | 1.14.0 | dpkg |
| Eigen | 3.4.0 | dpkg |
| NumPy / SciPy | 1.26.4 / 1.11.4 (Python tools only) | python |
| Open3D | **not installed** | `import open3d` → ModuleNotFoundError |

Languages: **C++17** for the hardware interface, IK plugin and perception. **Python** for launch files and offline tools (`scripts/*.py`). **Arduino C++** for the Teensy firmware.

### 1.2 Workspace packages and folders
| Path | Kind | Status |
|---|---|---|
| `src/annin_ar4_description` | URDF/xacro (Annin AR4 base, `ar_model` mk3, `mesh_dir: ar4_mk5`) + scene links | **Active** |
| `src/annin_ar4_moveit_config` | MoveIt config + `launch/demo.launch.py` (the robot launch) | **Active** |
| `src/ar4_custom_ik_plugin` | MoveIt `KinematicsBase` plugin, analytic IK | **Active** |
| `src/ar4_hardware` | ros2_control `SystemInterface` plugin `ar4_hardware/MksSystem` (backends `mock` / `mks`) | **Active** |
| `src/ar4_perception` → `pipeline_node` | Perception ROS node (SIFT + depth + ICP) | **Active** (untracked) |
| `src/ar4_perception` → `sift_detector_node`, `launch/sift_detection.launch.py`, `config/sift_detection.yaml` | Older SIFT-only 2D node | Legacy ("node cũ", `VAN_HANH.md:200`) |
| `src/ar4_perception/core/src/ppf_pose.cpp` | PCL PPF matcher | Compiled, **disabled** (`ppf_enable: false`, `pipeline.yaml:38`) |
| `src/ar4_perception/core/src/preprocessor.cpp`, `input_validator.cpp` | Older filter/validator | Compiled into `ar4_core`, **used only by tests** (no call in `pipeline.cpp`/nodes) |
| `src/ar4_perception/tools/` | `ar4_offline`, `ar4_eval`, `ar4_gen_synth` (offline evaluation) | Offline only; not built by ament (`CMakeLists.txt:144-147`) |
| `src/ros2_astra_camera` (`astra_camera`, `astra_camera_msgs`) | Orbbec's official ROS 2 driver (`github.com/orbbec/ros2_astra_camera`) + local `astra_pro_jazzy.launch.py` | **Active** |
| `src/moveit2_calibration` | Third-party hand-eye GUI (installed 2026-11-28) | Experimental; result **not used** |
| `src/ar4-bin-picking-docs (2)` | Design docs and plans (no `package.xml`) | Docs only; the plans (e.g. vacuum sequence in `docs/plans/motion_planning.md:26`) are **not implemented** |
| `tests/mks_passthrough/` | Teensy 4.1 firmware (`.ino`) | **Active** firmware |
| `scripts/` | `mks_tool.py` (Tk GUI), `mks_rs485.py` (codec/dump), `charuco_calib.py`, `aruco_tools.py`, `capture_*.py`, `start_camera.sh`, `mks_sim.py` (fake bus) | Tools |
| `scripts/handeye_auto.py`, `j5_ratio_test.py`, `j5_backlash_test.py` | Calibration experiments | Experimental |
| Old "Design A" (`firmware/ar4_mks_bridge`, `tests/j1_bench`, `scripts/build_ar4_firmware.sh`, `physical_calibration.yaml`) | Teensy as a protocol bridge | **Removed** (deleted in the working tree; archived `backups/design_a_teensy_bridge_2026-11-25.tar.gz`) |

### 1.3 Division of computation
| Layer | Computes | Evidence |
|---|---|---|
| **Host PC** | Perception; IK/FK (custom plugin); OMPL planning; time parameterization (TOTG); JTC trajectory sampling at 60 Hz; joint↔encoder conversion; the MKS packet codec; streaming setpoints (lead + speed); homing sequence; driver-config check; following-error, staleness and fault supervision (`Bridge`) | `system.cpp`, `mks_bus.hpp`, `bridge.hpp`, `controllers_mock.yaml:3` |
| **Teensy 4.1** | Forwards bytes USB↔`Serial5`; E-stop input; host-loss watchdog; on a trip, sends `F7` emergency stop to all 6 drivers and latches. **No IK, PID, trajectory or unit conversion.** | `mks_passthrough.ino:1-11` |
| **MKS SERVO drivers** (42D/57D/28D/35D) | Closed-loop FOC on the motor encoder (Mode `SR_vFOC`); position mode 4 (`F5`) with internal speed/acceleration ramp; homing to the switch on `IN_1` (`0x91`) | `mks_codec.hpp:29`, `VAN_HANH.md:44-53` |

### 1.4 Visualization and monitoring
- **RViz2** with the MoveIt MotionPlanning panel (`annin_ar4_moveit_config/rviz/moveit.rviz`, started by `demo.launch.py`).
- **rqt_image_view** on `/ar4_pipeline/debug_image`. The image shows the ROI polygon (magenta), box frames (green = picked, yellow = valid, red = rejected), the suction point and normal, model axes, and numbered pose lines (`pipeline_node.cpp:285-291`, `pipeline.hpp`).
- **Terminal logs** (per-detect summary and timing, `pipeline_node.cpp:280-283`) and `/diagnostics` (`diagnostic_msgs/DiagnosticArray`, 10 Hz timer, `system.cpp:138,161`).
- **Tkinter GUI** `scripts/mks_tool.py`, for driver configuration only (not used at run time).
- Optional point-cloud view: `rviz2 -d src/ros2_astra_camera/astra_camera/rviz/pointcloud.rviz` (`VAN_HANH.md:168`).

---

## 2. Active ROS 2 node graph and launch flow

Three terminals (`VAN_HANH.md` §3.2, §5, §6):

```
T1  ros2 launch annin_ar4_moveit_config demo.launch.py backend:=mks \
      port:=/dev/serial/by-id/usb-Teensyduino_USB_Serial_18441150-if00
T2  scripts/start_camera.sh depth_registration:=true \
      color_info_url:=file:///home/tan/f_project/data/calib/astra_color_640x480.yaml
T3  ros2 launch ar4_perception pipeline.launch.py
    ros2 service call /ar4_pipeline/detect std_srvs/srv/Trigger   # one detection per call
```

### 2.1 `demo.launch.py` (robot), `src/annin_ar4_moveit_config/launch/demo.launch.py`
Startup order: `robot_state_publisher` and `ros2_control_node` → one `spawner` (timeout 1800 s, because MKS homing blocks `on_configure`) → **only if the spawner exits 0**: `move_group` + `rviz2`. If `ros2_control_node` exits (homing halt), the whole launch shuts down (`demo.launch.py:222-247`).

| Node / executable | Interfaces | Key parameters |
|---|---|---|
| `robot_state_publisher` | sub `/joint_states`; pub `/tf`, `/tf_static` | `robot_description` = xacro `ar4_hardware/urdf/ar4_mks.urdf.xacro` (args `ar_model`, `backend`, `port`) |
| `ros2_control_node` (`controller_manager`) | hardware plugin `ar4_hardware/MksSystem`; pub `/diagnostics` | `update_rate: 60` (`ar4_hardware/config/controllers_mock.yaml`, used for both mock and mks) |
| ↳ `joint_state_broadcaster` | pub `/joint_states` (`sensor_msgs/JointState`), `/dynamic_joint_states` | — |
| ↳ `joint_trajectory_controller` | action server `/joint_trajectory_controller/follow_joint_trajectory` (`control_msgs/action/FollowJointTrajectory`) | command `position`; state `position, velocity`; tolerances: trajectory 0.15 rad, goal 0.02 rad, `goal_time` 1.0 s, `stopped_velocity_tolerance` 0.03 |
| `move_group` (`moveit_ros_move_group`) | action client → JTC via `MoveItSimpleControllerManager`; standard MoveIt services/actions (`/move_action`, `/plan_kinematic_path`, …) | pipelines `ompl` (default) + `pilz`; `kinematics.yaml`; `joint_limits.yaml`; execution duration scaling 1.2, goal margin 0.5 s, start tolerance 0.01 |
| `rviz2` | MotionPlanning plugin | `moveit.rviz` |

### 2.2 Camera: `astra_camera astra_pro_jazzy.launch.py` (via `scripts/start_camera.sh`)
Namespace/node `camera/camera`. Topics used: `/camera/rgb/image_raw`, `/camera/rgb/camera_info`, `/camera/depth/image_raw`, `/camera/depth/camera_info`, `/camera/depth/points`. TF: `camera_link → camera_color_frame → camera_color_optical_frame`, `camera_link → camera_depth_frame → camera_depth_optical_frame` (`ob_camera_node.cpp:308-312,446-451`; log `optical_frame_id : camera_color_optical_frame`).

### 2.3 `ar4_perception pipeline.launch.py`
| Node | Interfaces | Parameters |
|---|---|---|
| `camera_world_tf` (`tf2_ros static_transform_publisher`) | `/tf_static` `world → camera_link` from `data/calib/camera_world.yaml` | asserts child == `camera_link` |
| `ar4_pipeline` (`ar4_perception/pipeline_node`, `ros/src/pipeline_node.cpp`) | **sub** (ApproximateTime, queue 10, `sync_slop_s` 0.03, SensorData QoS): `/camera/rgb/image_raw`, `/camera/depth/image_raw`, `/camera/rgb/camera_info` (remapped to both colour and depth info); **pub** `~/pick_pose` `geometry_msgs/PoseStamped`, `~/poses` `geometry_msgs/PoseArray`, `~/debug_image` `sensor_msgs/Image`; **srv** `~/detect` `std_srvs/srv/Trigger`; TF listener | `config/pipeline.yaml` (all values in §3); `template_dir` `models/milk`, `model_ply` `models/milk_box_180_color/milk_box_180_color.ply`, `background_path` '' (off), `ppf_enable` false |

The node is idle unless called: `continuous: false`. Each `~/detect` call collects `detect_frames: 5` synchronized frames within `detect_timeout_s: 3.0` and runs once. The reply is `"pick x y z (frame), N poses, T ms"`, or `success=false` with the reason (`pipeline_node.cpp:150-168, 292-299`).

**Output frame:** `pick_pose` and `poses` carry the colour image header, i.e. **`camera_color_optical_frame`, not `base_link`/`world`** (`pipeline_node.cpp:244,263`). World coordinates appear only in the log text (`describePoses`).

---

## 3. Camera driver and perception pipeline

### 3.1 Acquisition
- Driver: **`ros2_astra_camera`** (Orbbec). Colour comes through **UVC** (`use_uvc_camera: True`, `uvc_camera_format: mjpeg`, VID 11205 / PID 1281). Depth comes through the **OpenNI2** SDK bundled with the driver (`astra_pro_jazzy.launch.py:11-60`).
- Resolution and rate: colour **640×480 @ 30 fps** MJPEG; depth **640×480 @ 30 fps**; IR off (`astra_pro_jazzy.launch.py:20-37`).
- Colour intrinsics come from `data/calib/astra_color_640x480.yaml` through `color_info_url`.
- **RGB-D registration** has three parts:
  1. Hardware registration `depth_registration:=true` (depth reprojected onto the colour grid; the driver's depth K is NaN, so both infos are remapped to the colour info, `pipeline.launch.py:31-36`).
  2. A constant shift `depth_shift_px: 9`: depth content is moved 9 px left on the raw colour grid (`pipeline.yaml:19`, `depth_cloud.hpp:10-13`).
  3. Colour and depth are both undistorted with the colour D (colour bilinear, depth nearest-neighbour), K unchanged (`alignFrames`).
- **Depth filtering**, in order:
  1. Per-pixel **median of 5 frames** (`medianDepth`).
  2. **Linear depth correction** `z_true = z_depth / (1 + a + b·x + c·y)`, with x, y the normalized ray coordinates and `[a,b,c] = [0.00139, −0.0707, −0.0086]` (`pipeline.yaml:20`, `depth_cloud.hpp:17-20`).
  3. Range gate **z ∈ [0.3, 1.2] m** (`z_range_m`).
  4. Voxel grid **3 mm**, then Statistical Outlier Removal **k = 50, σ = 2.0** (`SceneConfig`, `pipeline.cpp:145-157`).

### 3.2 Libraries actually included (active code)
OpenCV (`features2d`/SIFT, `calib3d`/`findHomography`, `solvePnPGeneric`, `imgproc`, `cv_bridge`); PCL (`VoxelGrid`, `StatisticalOutlierRemoval`, `SACSegmentation` RANSAC plane, `EuclideanClusterExtraction`, `NormalEstimationOMP`, `KdTreeFLANN`, `IterativeClosestPointWithNormals`, `ExtractIndices`); Eigen; `message_filters`; `tf2_ros` (`pipeline_node.cpp:1-26`, `CMakeLists.txt:14-15`, `rg pcl::` in `core/src`). **No Open3D, NumPy or SciPy** in the C++ pipeline.

### 3.3 ROI
- **2D:** a 6-point convex polygon `roi_poly_px: [460,457, 441,458, 241,460, 226,460, 236,241, 442,239]` (undistorted colour px). It is the inner bin outline (URDF bin ±0.147 m, z 0.003/0.135) projected through the `camera_world.yaml` TF. The working rectangle = its bounding box. SIFT keypoints and depth points are kept only inside the polygon (`pipeline.yaml:5`, `pipeline.cpp:130-140`). There is an alternative ArUco-based ROI tool (`scripts/aruco_tools.py bin-roi`, markers 20/21/22).
- **3D:** an axis-aligned box in `world`, **x [−0.173, 0.131], y [−0.477, −0.173], z [−0.007, 0.5] m** (`bin_crop_m`, `pipeline.yaml:27`). It is applied to the depth-branch cloud through the TF `world ← camera_color_optical_frame`. With no TF, `~/detect` fails with "bin crop: no TF".
- **Floor check:** the bin floor is at `world` z = **0.003 m**. A RANSAC plane counts as the floor only if it is within **5° / 12 mm** of it. If the largest plane holds ≥ 50 % of the points but is off by > 5°, `~/detect` fails with "floor rejected" (`pipeline.yaml:32`, `depth_pose.hpp`).

### 3.4 6-DoF pose estimation (as run by `runPipeline`, `core/src/pipeline.cpp:83-203`)
Object model: PLY `milk_box_180_color.ply` (mm, scaled 0.001, voxel 3 mm, normals r = 6 mm; `model_prep.hpp`). Box extents in the model frame: **X 45 × Y 30 × Z 120 mm** (`box_dims`, `init_pose.hpp`, `pick_select.hpp`). Six faces with SIFT templates `models/milk/{front,back,long_a,long_b,end_a,end_b}.png`. The face→axis table is `defaultFaces()` (front +Y, back −Y, long_a +X, long_b −X, end_a +Z, end_b −Z).

**Branch A: SIFT-seeded pose (`source = "sift"`)**
1. **2D preprocessing:** grayscale → **CLAHE** clip 2.0, tiles 8×8 → ROI **upscaled ×2** (cubic) (`sift_detector.cpp:35,99`). Background subtraction and shadow removal exist (`bg_threshold 25`, `shadow_*`) but are **off** because `background_path` is ''.
2. **SIFT:** `cv::SIFT::create()` with OpenCV defaults. **FLANN** kNN, k = 2. **Lowe ratio 0.75**. Homography by `findHomography(RANSAC, 4.0 px)`.
   - Minimum inliers: **15** for front/back/long_a/long_b, **10** for end_a/end_b.
   - Quad checks: convex, area ≥ **400 px²**, aspect ratio within **[0.5, 2.0]** of the template's.
   - Best face = the most inliers. Up to **8 boxes** per frame: after each detection, keypoints inside the quad (plus a margin of 0.3 × its shorter edge) are removed and matching repeats (`sift_detector.cpp:110-170`).
3. **Local cloud** (`cropScene`): depth inside the quad + 10 px margin → voxel 3 mm → SOR 50/2.0 → floor-plane removal (RANSAC 5 mm, min fraction 0.15, margin 8 mm) → normals r = 9 mm (`scene_crop.hpp`).
4. **Initial pose** (`estimateInitPose`, hybrid SIFT + depth):
   - Points inside the quad shrunk to 0.9.
   - **RANSAC plane** (4 mm, 200 iterations, ≥ 30 points, inlier fraction ≥ 0.5), then a PCA re-fit.
   - The 4 SIFT corners are back-projected as **rays and intersected with the plane**. Each 3D edge must match the face size within **10 mm**, and `|n·ray| ≥ 0.2`.
   - Rotation from the face table. IPPE `solvePnPGeneric` is computed **for logging only** (`init_pose.hpp`, `init_pose.cpp:47-144`).
5. **ICP refinement** (`refinePose`): **point-to-plane** (`pcl::IterativeClosestPointWithNormals`).
   - Two stages with max correspondence **10 mm → 5 mm**, 30 iterations each, ε = 1e-6.
   - Only model points that face the camera are used (`n·p < −0.2·|p|`), at least 50 of them.
   - Accepted if **fitness ≥ 0.6** (inlier distance 5 mm), **RMSE ≤ 3 mm**, rotation jump **≤ 15°**, translation jump **≤ 25 mm** (`icp_refine.hpp`, `icp_refine.cpp:45-58`).
   - If the init fails and PPF is enabled, PPF hypotheses are tried instead (disabled by default).

**Branch B: depth-only pose (`source = "depth"`, finds boxes SIFT missed)**, `estimateDepthPoses` (`depth_pose.cpp:336-536`):
1. Bin cloud (polygon mask → 3D crop → voxel 3 mm → SOR 50/2.0). Points within **8 px** of the ROI/outline border are dropped.
2. **Floor:** RANSAC 6 mm, fraction ≥ 0.2, checked against the TF floor. Points within 6 mm of the floor are dropped.
3. Points within 8 mm of any SIFT pose are removed.
4. Normals r = 9 mm → **Euclidean clusters** (tolerance 6 mm, ≥ 150 points) → up to **3 planes per cluster** (RANSAC 4 mm, 200 iterations, ≥ 60 points, normal agreement cos ≥ 0.5).
5. Patches are matched to box faces by size (tolerance 8 mm, ≥ 50 % of the long side visible).
6. Point-to-plane ICP with `min_fitness` **0.5** and translation jump ≤ 30 mm, then a weak-direction pull towards the face fit (`weak_prior 0.25`). Duplicates within 20 mm are merged.
7. Depth poses that straddle a SIFT quad (one fit across two boxes) are dropped (`straddlesQuad`, `pipeline.cpp:180-186`).

### 3.5 Multi-object filtering and pick priority (`selectPicks`, `core/src/pick_select.cpp`, `pick_select.hpp`)
- Candidates closer than 20 mm are merged (the higher fitness is kept).
- **Top face** = the face whose outward normal points most towards the camera. **Suction point = centre of that face** (`pick_select.cpp:34-35,80-82`).
- **Rejection codes:**

  | Code | Rule |
  |---|---|
  | `below_floor` | lowest corner > 25 mm under the floor |
  | `tilt` | face normal vs floor normal > **30°** |
  | `occluded` | scene points > 10 mm above the face inside the cup cylinder (Ø 20 mm) |
  | `covered` | > 1 % of the face > 10 mm above it |
  | `overhang` | > 3 % of points seen through the face, > 6 mm behind it (6 mm inset) |
  | `few_points` | < 15 points under the cup |
  | `not_flat` | RMS plane residual under the cup > 3 mm |
  | `wall` | suction point < 30 mm from the bin outline/ROI |
  | `small_face`, `duplicate` | also listed in the header |
  | `occluded` (extra) | a SIFT quad with < 20 % depth pixels covers > 15 % of the top face (`pipeline.cpp:160-201`) |

- **Ranking:**
  1. **Highest box first:** the box's highest corner above the floor. Boxes within **10 mm** of the current highest form one band.
  2. Inside a band, **score = 1.0·cos(tilt) + 0.5·fitness + 0.5·min(wall_dist / 0.05 m, 1)** (`pick_select.cpp:153-154`).
  3. Scores within **0.1** of the band's best tie. The tie goes to the smaller camera x, then the smaller y (15 mm column tolerance), so a repeated scene always picks the same box.
- **Pick orientation** (`pipeline_node.cpp:255-263`): z = −(face normal) (approach), x = box long axis (model Z) projected onto the face plane, y = z × x. The code comments that this convention "needs confirmation".

---

## 4. Camera-to-robot calibration and frames

### 4.1 Intrinsics
ChArUco board **DICT_4X4_50, 7×5 squares, 36 mm square, 27 mm marker** (`scripts/charuco_calib.py:24-26`), solved with `cv2.aruco.calibrateCameraCharuco` and `CALIB_FIX_K3` (`charuco_calib.py:188,210`). Result `data/calib/astra_color_640x480.yaml`: fx 591.119, fy 592.247, cx 325.395, cy 251.144; plumb-bob D = [0.06976, −0.05689, 0.007562, 0.000719, 0].

### 4.2 Extrinsic (active), eye-to-hand, camera fixed on a post
- **Method** (`data/calib/camera_world.yaml:15-17`):
  - **Tilt and height** come from the ChArUco board lying on the bin floor: board pose by `cv2.aruco.estimatePoseCharucoBoard` (`charuco_calib.py:50`, called from `.cache/charuco/fit_floor.py:10`), corrected for a 3.3 mm plate.
  - **x/y and yaw** come from the four outer rim edges: sub-pixel gradient edges, then `cv2.fitLine` with a Huber loss, intersected with the rim plane (`.cache/charuco/cam_world2.py`).
  - The bin pose itself is taken from `ar.urdf.xacro`.
  - Post-tuning: on 2026-11-28 the bin and camera y were shifted +14 mm after a tape measurement.
  - ⚠ Both scripts live in `.cache/`, which is **gitignored**: the method is not in the repo.
- **Saved transform** (`world → camera_link`, published static by `pipeline.launch.py`; `world` = robot base, since `base_link` sits at the `world` origin, `ar.urdf.xacro:16`):
  - translation **(0.13024, −0.34796, 0.92288) m**
  - quaternion xyzw **(−0.576213, 0.002858, 0.817282, 0.004471)** → RPY (xyz) ≈ (−0.08°, 70.37°, 179.32°)
  - R = [[−0.3359, −0.0106, −0.9418], [0.0040, −0.9999, 0.0098], [−0.9419, −0.0005, 0.3359]] (camera_link +x, the viewing axis, points down at 19.6° from vertical)
- **Hand-eye (implemented, NOT used):**
  - `charuco_calib.py handeye` uses `cv2.calibrateHandEye(..., method=cv2.CALIB_HAND_EYE_PARK)` with the eye-to-hand trick (ee→base passed as gripper2base; board on the J6 flange) (`charuco_calib.py:235-243`).
  - `src/moveit2_calibration` is installed as well.
  - Results are kept but rejected: `data/calib/base_to_camera_INVALID_2026-11-27.yaml`; `VAN_HANH.md:292` "Hand-eye … CHƯA dùng được". The cause on record (PROJECT_MEMORY §1) is that J5 does not repeat: up to 8.7° of backlash.

### 4.3 TF tree (verified from URDF and launch files)
```
world ─┬─ base_link → link_1 → … → link_6 → ee_link          (robot_state_publisher; ee = flange + l6 41 mm)
       ├─ work_board ─┬─ bin                                 (URDF fixed links, collision)
       │              └─ cam_frame                           (post + camera body, collision)
       └─ camera_link ─┬─ camera_color_frame → camera_color_optical_frame   (static: pipeline.launch.py; driver)
                       └─ camera_depth_frame → camera_depth_optical_frame
```
**Not present:** an object frame on TF (box poses are only in `PoseArray`/`PoseStamped`), and a suction/TCP frame (the URDF has no gripper; `ar.urdf.xacro:2`; the IK tip is `ee_link`).

---

## 5. Kinematics and motion planning

- **MoveIt 2 is used** for planning and execution.
  - Planning group `ar_manipulator` (joint_1…6 + `ee_joint`) (`srdf/ar_macro.srdf.xacro:8-15`).
  - Default planner **OMPL `RRTConnectkConfigDefault`**; the **Pilz** pipeline is also loaded (`ompl_planning.yaml`, `demo.launch.py:115-121`).
  - Response adapters: `AddTimeOptimalParameterization`, `ValidateSolution`.
  - Joint limits for planning: **30°/s, 15°/s²** on every joint. Pilz Cartesian limits: 0.05 m/s, 0.01 m/s², 5°/s (`joint_limits.yaml`).
  - Execution: `MoveItSimpleControllerManager` → JTC → `MksSystem` (ros2_control).
  - **Commanding is manual** (RViz Plan/Execute). There is no programmatic pick, no Cartesian path and no custom planner or polynomial/SLERP code.
- **IK:** `ar4_custom_ik_plugin/AR4KinematicsPlugin` (`kinematics.yaml`), a MoveIt `KinematicsBase` plugin.
  - Model (standard DH fitted to the Annin URDF, `base_link → ee_link`, mm/deg; `ar4_custom_ik_plugin/README.md`):
    `FK(q) = Rx(π) · Π dh(d_i, q_i + off_i, a_i, α_i) · Tz(41)`

    | i | d | a | α | offset |
    |---|---|---|---|---|
    | 1 | −169.78 | 64.15 | 90 | 90 |
    | 2 | 0 | 305 | 0 | −90 |
    | 3 | 0 | 0 | 90 | 180 |
    | 4 | 222.94 | 0 | 90 | 180 |
    | 5 | 0 | 0 | −90 | 0 |
    | 6 | 0 | 0 | 0 | −90 |
  - **8 analytic branches** (`ar4_custom_ik_solver.cpp:143-240`):
    - θ1 = atan2(wy, wx) ± asin, plus the π alternative (branches 1–4 vs 5–8);
    - elbow ±acos of a planar 2-link (a2, d4) (branches {1,2,5,6} vs {3,4,7,8});
    - wrist ±β, ZYZ (odd vs even branches).
  - **Singularities:**
    - wrist singular when |sin β| < 1e-5 (`singular_epsilon`): the branch is dropped and a **damped-least-squares numerical fallback** solves it (≤ 80 iterations, damping 0.01, FD step 1e-6 rad, max step 0.2 rad);
    - wrist centre on the J1 axis (ρ ≈ 0) or outside the reach: the branch is rejected.
  - Every solution is FK-validated (≤ 0.1 mm, ≤ 0.001 rad).
  - **Branch selection:** sort by **score = Σ wᵢ·Δqᵢ² (shortest angle to the seed, w = [1, 1, 1, 0.35, 0.35, 0.20]) + 0.001·(normalized pos² + ori²)**. Numerical solutions get +0.0001; a tie goes to the lower branch index (`ar4_custom_ik_solver.cpp:63-70,341,497-508`).
  - **J4 limited to [−90°, 90°]** for IK (`joint_limit_lower/upper`, `kinematics.yaml`), chosen because J5 backlash is smaller there.
- **Joint limits** (URDF, calibrated to the switches; `annin_ar4_description/config/mk3.yaml`):

  | Joint | J1 | J2 | J3 | J4 | J5 | J6 |
  |---|---|---|---|---|---|---|
  | Range (°) | ±170 | −33.5…90 | −80.8…58.2 | −182…176 | ±105 | ±180 |
- **Collision objects** are **fixed URDF links**, not runtime planning-scene objects (`annin_ar4_description/urdf/ar.urdf.xacro`):

  | Object | Geometry | Placement |
  |---|---|---|
  | `work_board` | box 600 × 800 × 17 mm | top at z = 0 |
  | `bin` | 5 boxes: 300 × 300 × 135 mm, walls/bottom 3 mm | right 220 mm / front 21 mm from the board edges |
  | `cam_frame` | 20 × 20 × 1000 mm post + 40 × 165 × 30 mm camera box tilted 20° at z 0.930 m | 34 mm left of the bin, 158 mm from the front edge |

  No gripper or tool collision body exists.

---

## 6. Grasp synthesis and pick-and-place logic

**NOT IMPLEMENTED.** What exists vs. what is missing:

| Item | State |
|---|---|
| Grasp point | Exists in perception only: top-face centre, approach = −normal (§3.5). Published in the camera frame. |
| TCP / suction offset | None (no gripper in the URDF; IK tip `ee_link` = flange + 41 mm). |
| Home / standby | SRDF named states `home` (all joints 0) and `upright` (J3 = −1.3788 rad = −79°) (`ar_macro.srdf.xacro:17-28`). After homing, each joint backs off **3°** from its switch (`mks_bus.hpp:83`). |
| Pre-grasp, grasp, retreat, pre-place, place waypoints | None in code. Planned only in `src/ar4-bin-picking-docs (2)/docs/plans/motion_planning.md:26` ("pregrasp→contact→vacuum seal→lift→drop→release→retreat"). |
| State machine, retries, empty-bin stop | None. The only "empty" signal is `~/detect` replying `success:false` / "no pick". |
| Vacuum ON dwell, solenoid release | None (no pins and no code, §8). |

---

## 7. Host PC ↔ Teensy 4.1 communication and joint→motor conversion

- **Interface:** the ros2_control hardware plugin `ar4_hardware/MksSystem` (no micro-ROS, no Python node).
  - It opens the Teensy USB-CDC port: launch arg `port`, default `/dev/ttyACM0` (`mks_mk3.yaml:5`), in practice `/dev/serial/by-id/usb-Teensyduino_USB_Serial_18441150-if00`.
  - termios **115200** 8N1, non-blocking (`serial_port.hpp:19-29`). USB CDC ignores the baud; the RS485 side runs at 115200 (`mks_passthrough.ino:13,51-52`).
- **Rates:**
  - controller_manager **60 Hz**;
  - the worker thread polls every ~1 ms (`system.cpp:533`);
  - the bus runs one request at a time, axis by axis: per axis an `F5` setpoint (or stop), then an encoder read `0x31`. The read is skipped if that axis's sample is < 40 ms old.
  - Reply timeout 10 ms × 4 attempts; a sample older than 100 ms is a driver fault (`mks_bus.hpp:38-50`).
- **Wire protocol (PC → Teensy → bus, byte-identical):** MKS RS485 frames (manual V1.0.6, `src/ar4_hardware/docs/vendor/`).
  - Request `FA addr code data… chk`, reply `FB addr code data… chk`, with **chk = (sum of all previous bytes) & 0xFF** (`mks_codec.hpp:16-28`).
  - Run-time codes:

    | Code | Use |
    |---|---|
    | `0x47` | read config (34 B; checks Mode = SR_vFOC (5), Respond, Active, HmTrig, EndLimit, Hm_Mode) |
    | `0x34` | read IO (switch) |
    | `0x91` | go home |
    | `0xF1` | motor status |
    | **`0xF5`** | position mode 4, absolute axis: `FA addr F5 rpm_hi rpm_lo acc pos[31:24] pos[23:16] pos[15:8] pos[7:0] chk`; rpm 0 + acc 0 = immediate stop; reply 1 status byte, 0 = refused |
    | **`0x31`** | encoder: reply int48, two's complement, 16384 counts per motor turn |
    | `0xF7` | emergency stop, sent only by the Teensy |

    The config tool (`scripts/mks_rs485.py`) also uses `0x48` and `0x9A`.
- **Teensy → PC:** raw driver replies, forwarded unchanged (`mks_passthrough.ino:94-96`).
- **Setpoint style:** **real-time streamed setpoints.** The JTC samples the MoveIt trajectory at 60 Hz, and the PC updates each axis's `F5` target as it goes. There is no trajectory buffer on the Teensy or the drivers.
  - Streaming law (`mks_bus.hpp:255-298`):
    - target = command + v·**0.15 s** lead (capped at 0.35 rad of joint);
    - speed = v + (command − predicted encoder) / **0.10 s**, converted to rpm = counts/s · 60 / 16384 and clamped to [1, `max_rpm`];
    - v = slope over the last 4 commands.
- **Joint → motor conversion** (`system.cpp:307-313`, `mks_bus.hpp:33`):

  **axis_counts = sign · (q − q_home) · ratio · 16384 / (2π)**

  q in rad. q_home = joint angle at the switch (axis = 0 after `0x91`). sign = configured, or measured during homing.

  | Joint | addr | ratio (motor turns per joint turn) | counts/deg | home_deg | sign | max_rpm |
  |---|---|---|---|---|---|---|
  | J1 | 1 | 76.8 (19.2·4) | 3495.3 | −170.0 | +1 | 500 |
  | J2 | 2 | 30.0 | 1365.3 | −35.5 | +1 | 200 |
  | J3 | 3 | 19.2 | 873.8 | +60.2 | +1 | 150 |
  | J4 | 4 | 56.0 (20·2.8) | 2548.6 | −184.0 | +1 | 400 |
  | **J5** | 5 | **9.837111997** = 2π·12.525 mm / 8 mm screw, **constant (linear)** | 447.7 | −105.0 | +1 | 100 |
  | J6 | 6 | 14.0 | 637.2 | +180.0 | −1 | 100 |

  All axes: `acc` 250, `follow_deg` 5.0 (following-error fault), home order `"123456"` (`mks_mk3.yaml:6,45-50`).
  - Velocity feedback = finite difference of the converted encoder positions (`system.cpp:376-384`).
  - The mock backend uses a synthetic ±3.6 rad ↔ ±3600 table, which is not calibration (`system.cpp:87-90`).

---

## 8. Teensy 4.1 firmware and MKS RS485 control

Firmware: `tests/mks_passthrough/mks_passthrough/mks_passthrough.ino` (97 lines, Arduino). Flashed with Arduino IDE, FQBN `teensy:avr:teensy41:usb=serial` (`VAN_HANH.md:85`).

- **Pinout in code:**

  | Function | Pin / port |
  |---|---|
  | RS485 | `Serial5` (TX5 = pin 20 → module RXD, RX5 = pin 21 ← module TXD), auto-direction transceiver, **115200 8N1** |
  | E-stop | **pin 39**, `INPUT_PULLUP`, pressed = LOW |
  | Status LED | `LED_BUILTIN` (on while latched) |
  | Vacuum pump, solenoid valve, limit switches | **none in code** (switches sit on each MKS `IN_1`: COM→IN_1, NC→EGND, `HmTrig High`; `VAN_HANH.md:52`) |
- **Bus:** one RS485 daisy chain, **addresses 1–6 = J1–J6**, all at 115200.
  - Drivers: J1/J3/J5 SERVO42D, J2 SERVO57D, J4 SERVO28D, J6 SERVO35D.
  - Required settings: Mode **SR_vFOC**, Respond on, Active **off**, Hm_Mode limit switch, HmTrig High, EndLimit **off**. The PC checks these with `0x47` before homing and refuses to run on a mismatch (`VAN_HANH.md:39-53`, `mks_bus.hpp:56-78`).
- **Homing** (PC-driven, `mks_bus.hpp:80-240`): for each joint in order: read IO `0x34` → `0x91` go home → wait for the zero and for `0xF1` = stopped → `F5` back-off **3°** at `zero_rpm`, checked within 1/64 motor turn. Any failure sends a speed-0 `F5` to every axis and halts the launch.
- **Firmware safety** (`mks_passthrough.ino:5-11,55-92`):
  - **E-stop:** LOW for ≥ 5 ms → trip.
  - **Host loss:** within 2000 ms of a forwarded motion frame (`FA addr` + `F4/F5/F6/FD/FE/91`), no host byte for **250 ms**, or the USB port closing (DTR falling edge), → trip.
  - **Trip action:** latch, stop forwarding host bytes, send `FA addr F7 chk` to addresses 1–6, **three rounds** with 5 ms gaps, LED on.
  - **Reset:** E-stop released **and** a new host port open (DTR rising edge).
- **PC-side safety** (`bridge.hpp`, `mks_bus.hpp`):
  - samples must be < 100 ms old;
  - command deadlines ≤ 100 ms;
  - following error > `follow_deg` (5°) on any joint → latched fault, all axes stop;
  - a refused `F5` → latched "invalid" fault;
  - on shutdown, a confirmed speed-0 `F5` round within 500 ms (`system.cpp:535-549`).
- **Not present:** brake control (the robot has no brakes, `VAN_HANH.md:110`), firmware-level limit switches, and any comms-timeout handling beyond the above.

---

*Method: environment commands; scoped reads of launch files, configs, URDF/SRDF, the C++ sources listed and the firmware; `rg` searches for vacuum, FSM and MoveGroup code across the tree (excluding build/, install/, log/, backups/, vendor packages). Pipeline logs `log/pipeline_2026-12-01_icpdebug.log` and `log/camera*` were used only to confirm frame names.*
