# Decision and measurement register

Status meanings: CONFIRMED=context supplied; PROPOSED=design baseline; CONFLICT=requires reconciliation; REQUIRED=unknown,
blocks the named dependent phase only. PARTIAL=mixed confirmed and unverified details. This register is not permission to invent values.

| Item | Status | Value / evidence to collect | Blocks |
|---|---|---|---|
| OS/ROS | CONFIRMED | Ubuntu 24.04 / Jazzy | — |
| Camera | CONFIRMED | Astra Pro, 640×480, nominal 1 m, eye-to-hand | — |
| Arm/tool | PARTIAL | User specifies AR4-style custom 6DOF; MK4 and suction are bundle assumptions, not verified in repo | tool-specific implementation |
| Motor backend | PARTIAL | Teensy 4.1 + MKS closed-loop RS485 confirmed by user; exact model/ServoD variant and firmware REQUIRED | live driver implementation |
| Objects | CONFIRMED | default 7–12 cm | — |
| Control mode | PROPOSED | Mode A; user to confirm vs standalone Teensy IK | real trajectory implementation |
| Task engine | PROPOSED | lifecycle coordinator + explicit FSM; BT.CPP optional | engine-specific implementation |
| Recognition path | CONFIRMED | User explicitly approved replacement on 2026-10-02: filtered ROI → PPF + ICP → pose validation; replaces mandatory RANSAC/clustering/HSV/PCA. Stages 3–4 remain optional/off by default; stage numbering maps responsibilities. Models, backend availability and quality gates still required | model data and validation gates |
| PPF backend | PROPOSED | OpenCV contrib surface_matching, verify install | PPF linkage |
| Repo map | CONFIRMED | Static inventory 2026-09-28: astra_camera 1.1.0 and astra_camera_msgs 1.0.1 only; see [repo map](repo-map.md) for revision/local changes | — |
| URDF/joints | PARTIAL | 2026-11-10: Annin `ar4_ros_driver` main (Jazzy) URDF, model mk3 (user), in `src/annin_ar4_description`; J6 `l6_length` 41 mm single source, IK yaml checked by `test_urdf_consistency`. Still REQUIRED: measured lengths (J6 flange), joint sign/zero vs MKS encoders, real limits, J5 transmission | robot execution |
| TF and intrinsics | REQUIRED | camera frame tree, calibration ID, residuals, TCP | metric grasp validation |
| Bin/portal | REQUIRED | dimensions, poses, wall thickness and camera body | scene qualification |
| Models | REQUIRED | CAD/scan, units/origin, symmetries, suction regions | model PPF |
| Cup/sensor | REQUIRED | radius/compliance, seal/release pressure and dwell | suction validation |
| Protocols | PARTIAL | 2026-11-10: PC holds the MKS FA/FB codec (manual V1.0.6, 0x31/0x47/0x48 bench-checked; F5 streaming + 0x91 homing NOT yet run on the arm), Teensy = passthrough + E-stop/watchdog/F7 (`tests/mks_passthrough`) | live hardware codec |
| Fault response | REQUIRED | stop/hold/brake/watchdog under gravity and carried load | live enable |
| Motion meaning | REQUIRED | conveyor/tray/independent objects, speed/acceleration | physical moving pick |
| Timing | REQUIRED | clock mapping, sensor/compute/bus/actuator delays and jitter | interception |
| Dataset | REQUIRED | recorded bag manifests + held-out labels | real performance claims |

Update entries with measured values, source path/version/date and affected gate. Do not
spread duplicate constants into plans. Runtime values belong in versioned YAML/URDF;
this file records rationale and evidence. When making a decision, update only affected
contract sections and list the migration; preserve unrelated plans.
