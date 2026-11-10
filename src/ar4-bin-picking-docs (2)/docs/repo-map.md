# Repository map and first implementation gate

Static audit: 2026-09-28, workspace `/home/tan/f_project`, Ubuntu 24.04 / ROS 2 Jazzy.
No source code changed, build run, camera started or live graph queried in this audit.

## Source inventory and reuse

| Actual path relative to workspace | Manifest / role | Reuse decision |
|---|---|---|
| `src/ros2_astra_camera/astra_camera` | `astra_camera` 1.1.0, ament_cmake; C++17 in CMake | Keep existing stage 0 driver and Python launch |
| `src/ros2_astra_camera/astra_camera_msgs` | `astra_camera_msgs` 1.0.1, ament_cmake / rosidl | Keep vendor camera interfaces; do not put picking messages here |
| `src/ar4-bin-picking-docs (2)` | Documentation only, no package.xml | Canonical current location of AGENTS.md and docs/ |

Driver checkout HEAD: `f7e71d9ce806e788cb48d8580aac2c778fba4214`.
Workspace README identifies upstream as https://github.com/orbbec/ros2_astra_camera.
HEAD alone does not identify the working tree: existing local changes affect CMake,
headers and camera/point-cloud/parameter/UVC sources; `astra_pro_jazzy.launch.py` is
untracked. Preserve these changes. No firmware/vendor implementation was audited.
No other package.xml, robot URDF/Xacro, SRDF or controller YAML was found under src/.
All `ar4_*` package names in architecture.md are proposed, not implemented packages.
J1–J6 are the user's physical joint labels, not verified URDF/controller joint names.
There is no evidence for actual ROS joint order, limits, signs, zeros or J5 transmission.

## Configured camera contract

Evidence: `astra_camera/launch/astra_pro_jazzy.launch.py`, package manifests,
CMake install rules and workspace README. Namespace/node: `/camera/camera`.
640×480 RGB and depth, configured 30 FPS; XYZ enabled; colored cloud and IR disabled.
Depth registration and color/depth synchronization are false. Do not assume RGB pixel
indices correspond to depth points. Stream rate and availability require live checks.

| Endpoint | Message | Frame evidence |
|---|---|---|
| `/camera/depth/points` | sensor_msgs/msg/PointCloud2 | `camera_depth_optical_frame`, prior README observation |
| `/camera/depth/image_raw` | sensor_msgs/msg/Image | same depth optical frame, prior observation |
| `/camera/depth/camera_info` | sensor_msgs/msg/CameraInfo | verify header with image on next live capture |
| `/camera/rgb/image_raw` | sensor_msgs/msg/Image | `camera_color_optical_frame`, prior README observation |
| `/camera/rgb/camera_info` | sensor_msgs/msg/CameraInfo | verify header with image on next live capture |

Launch remaps `color/image_raw` and `color/camera_info` to `rgb/...`; this does not
rename frames. Source lines 308–328 in `ob_camera_node.cpp` construct camera/body/
optical names from camera_name and stream name. Targeted inspection was necessary:
`constants.h` contains a different color optical default (`camera_optical_color_frame`),
and the UVC source has its own fallback. Prefer actual header.frame_id at runtime;
do not infer active names from a constant alone. `camera_link`, `camera_depth_frame`
and `camera_color_frame` are source-configured names, not a newly verified live tree.
Camera TF publication is enabled, configured 10 Hz. Do not assume parent topology or
calibration accuracy from this flag. World/base/bin/tool transforms are not supplied.

Publisher QoS strings are `default`, not an explicitly configured SensorDataQoS.
A proposed perception subscriber uses SensorDataQoS; record actual publisher QoS via
`ros2 topic info -v` at integration. No joint_states, trajectory action, perception,
tracking or diagnostics producer is established by this source inventory.

## Missing information and conflicting instructions

- Recognition decision updated 2026-10-02: user approved ROI→PPF+ICP in place of
  mandatory RANSAC/clustering/HSV/PCA. Stage numbers remain a responsibility map;
  plane removal and segmentation are optional/off by default. This decision does
  not establish a matcher implementation; the source inventory above is dated.
- Confirm tool type (bundle assumes suction), MK4 specificity, exact MKS model/firmware
  and Mode A versus standalone Teensy IK before dependent implementations.
- Obtain host↔Teensy packet specification and MKS register/packet map, checksums,
  units, feedback semantics, timing and tested stop/watchdog behavior. None inferred.
- Obtain actual URDF joint names/order, geometry, limits, reductions and J5 linkage;
  bin/portal geometry, measured ROI, camera calibration and tool transform.
- Intrinsics validity, RGB/depth alignment, live TF topology and timestamp/QoS behavior
  need recorded evidence. Prior successful streaming does not establish calibration.

## Proposed first phase: P0, validate depth-cloud input only

Scope: stage 0 consumer boundary, before stage 1 filtering. Reuse `astra_camera` and
its existing launch without changing vendor code. Introduce `ar4_perception` only
because this inventory has no equivalent processing package. Use standard messages;
no ar4_interfaces, robot model, hardware driver or matcher is needed for this phase.
This is a proposal, not an implementation completed by the documentation audit.

Allowed new files for that implementation:

- `src/ar4_perception/package.xml`, `CMakeLists.txt`
- `src/ar4_perception/include/ar4_perception/input_validator.hpp`
- `src/ar4_perception/src/input_validator.cpp`, `input_validator_node.cpp`
- `src/ar4_perception/config/input_validation.yaml`
- `src/ar4_perception/launch/input_validation.launch.py`
- `src/ar4_perception/test/test_input_validator.cpp`, `test_input_validation_launch.py`
- Update only this phase's entries in `docs/interfaces.md`, `docs/testing.md` and
  `docs/decisions.md` inside the current documentation bundle.

Proposed boundary: subscribe `/camera/depth/points`; publish validated cloud on
`/perception/validated_points` (PointCloud2, SensorDataQoS, proposed new endpoint)
and node-specific status on `/diagnostics` (DiagnosticArray). Keep source timestamp
and frame. Validate field types/offsets, point_step/row_step/data length, endianness,
empty/all-nonfinite content, timestamp age and required frame. Reject malformed,
nonfinite or stale input explicitly; do not silently reuse the last valid frame.
On rejected input publish an empty validated cloud and diagnostic error so downstream
consumers invalidate previous data. Timeout also clears validity once and reports
missing input. Define zero/future time and simulated-clock-reset behavior in tests.
No TF lookup is necessary because this phase performs no coordinate transformation.

Acceptance gates:

1. Package-scoped Jazzy build and tests pass; Python launch starts the validator
   against synthetic PointCloud2 fixtures without camera or robot hardware.
2. Valid organized/unorganized XYZ fixtures preserve fields, values, acquisition
   stamp and frame; unsupported encodings produce an explicit diagnostic.
3. Empty, NaN/Inf, malformed layout, missing frame, stale/future timestamp and timeout
   fixtures produce no usable cloud; valid→invalid sequence never retains a target.
4. Queue depth is bounded to one pending input; sustained synthetic input cannot
   accumulate an unbounded queue. Parameter validation rejects invalid timeout values.
5. One publisher→validator→subscriber integration fixture verifies compatible QoS,
   preservation of headers and invalidation. No perception accuracy or real-time
   deadline claim is made from synthetic tests.

Measured ROI and calibration block later geometry-dependent work, not this P0 gate.
Keep SOR/VoxelGrid for a subsequent stage 1 phase after the input boundary is tested.

## Astra Pro cleanup (2026-09-28)

Camera checkout now retains only `astra_pro_jazzy.launch.py`; legacy XML launches,
other-model/multi-camera presets and unused helper scripts were removed. Shared
driver/SDK and both ROS packages remain. USB rule source is limited to the recorded
Astra Pro depth 0403 and RGB 0501 IDs; installed system rules were not changed.
