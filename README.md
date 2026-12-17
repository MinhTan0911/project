# AR4 bin picking — ROS 2 Jazzy

A 6-DOF **Annin Robotics AR4** arm picks milk boxes (Vinamilk 180 ml, 123 × 46 × 32 mm) out of a bin.
A fixed **Orbbec Astra Pro** RGB-D camera looks into the bin (eye-to-hand). The perception pipeline finds
the boxes and a suction point, and MoveIt 2 plans the arm motion. The joints are **MKS SERVO** closed-loop
stepper drivers on one RS485 bus, reached through a Teensy 4.1.

Operating notes with every command (Vietnamese): **[VAN_HANH.md](VAN_HANH.md)**.

## System overview

```
 Astra Pro ──► ar4_perception ──► /ar4_pipeline/pick_pose        (pick FSM: not written yet)
 (RGB 640x480    SIFT on 6 box-face templates
  + registered   + depth plane / clustering + ICP
  depth)         → box poses, ranked suction point

 RViz / scripts ──► MoveIt 2 (OMPL, Pilz; custom analytic IK) ──► JointTrajectoryController
                                                                     │ position + velocity, 60 Hz
                     ar4_hardware (ros2_control SystemInterface) ◄───┘
                     supervision: limits, watchdog, E-stop, faults; mock or MKS backend
                                     │ USB
                     Teensy 4.1 ── byte passthrough + local E-stop / host watchdog
                                     │ RS485, 115200
                     6 × MKS SERVO42D/57D/28D/35D ── motor closed loop, homing to limit switches
```

Control split: the **PC** does IK/FK, trajectory planning and sampling, and unit conversion. The **Teensy**
only does local supervision. The **MKS drivers** close the motor loop. There is no PID, IK or planner on the
Teensy.

## Packages and folders

| Path | What it is |
|---|---|
| `src/annin_ar4_description` | URDF/xacro of the arm (mk3 geometry) and the work cell: table, bin, camera post |
| `src/annin_ar4_moveit_config` | MoveIt 2 config, `demo.launch.py` (mock or real robot), hand-eye RViz launch |
| `src/ar4_custom_ik_plugin` | Analytic IK plugin for MoveIt (wrist kept at J4 ∈ [−90°, 90°]) |
| `src/ar4_hardware` | ros2_control hardware plugin: mock backend and MKS RS485 backend (homing, F5 streaming) |
| `src/ar4_perception` | Perception library `ar4_core`, `pipeline_node`, offline tools (replay, synthetic eval) |
| `tests/mks_passthrough` | Teensy 4.1 firmware: USB ↔ RS485 passthrough with E-stop and watchdog |
| `scripts/` | Camera start and udev rules, MKS RS485 tools (`mks_tool.py` GUI, `mks_rs485.py`, `mks_sim.py`), ChArUco intrinsics, SIFT template capture |
| `models/` | Box model (PLY) and SIFT face templates |
| `data/` | Camera calibration (`data/calib`), hand-eye samples, live perception test cases, MKS config dump |
| `patches/` | Local changes to the two external source repos (see Setup) |
| `docs/reports/` | Thesis reports (software audit, vision report, PPF report, flowchart) |
| `PROJECT_MEMORY.md`, `AGENTS.md` | Project log and current decisions; rules for AI coding agents |

## Setup

Ubuntu 24.04, ROS 2 Jazzy, MoveIt 2, ros2_control, OpenCV 4, PCL. Paths in the scripts and docs assume the
workspace is at `/home/tan/f_project`.

Two packages come from external repos with local fixes for Jazzy, kept as patches:

| Folder | Upstream | Base commit | Patch |
|---|---|---|---|
| `src/ros2_astra_camera` | https://github.com/orbbec/ros2_astra_camera (`master`) | `f7e71d9` | `patches/ros2_astra_camera.patch`: Jazzy includes and API, `astra_pro_jazzy.launch.py`, depth `camera_info` when registered, UVC mode crash |
| `src/moveit2_calibration` | https://github.com/AndrejOrsula/moveit2_calibration (`ros2_port`) | `0263c8c` | `patches/moveit2_calibration.patch`: Jazzy header fixes |

```bash
git clone git@github.com:MinhTan0911/project.git f_project && cd f_project
git clone https://github.com/orbbec/ros2_astra_camera.git src/ros2_astra_camera
git -C src/ros2_astra_camera checkout f7e71d9ce806e788cb48d8580aac2c778fba4214
git -C src/ros2_astra_camera apply ../../patches/ros2_astra_camera.patch
git clone -b ros2_port https://github.com/AndrejOrsula/moveit2_calibration.git src/moveit2_calibration
git -C src/moveit2_calibration checkout 0263c8c8aa8f1b548bf152969900d74b3fbf9a75
git -C src/moveit2_calibration apply ../../patches/moveit2_calibration.patch

source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
./scripts/install_camera_usb_rules.sh      # once, needs sudo; reconnect the camera afterwards
```

If GCC crashes while compiling the camera driver, build it alone with one job:
`CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon build --symlink-install --executor sequential --packages-select astra_camera_msgs astra_camera`.

The two patches were checked to reproduce the local trees exactly. The full sequence above has not been
run from a fresh clone.

## Running

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash

# Simulated arm (default, no hardware)
ros2 launch annin_ar4_moveit_config demo.launch.py

# Real arm: homes all six joints at start-up, keep a hand on the E-stop
ros2 launch annin_ar4_moveit_config demo.launch.py backend:=mks \
  port:=/dev/serial/by-id/usb-Teensyduino_USB_Serial_<serial>-if00

# Camera for perception (colour 640x480 + depth registered to colour + calibrated intrinsics)
scripts/start_camera.sh depth_registration:=true \
  color_info_url:=file://$PWD/data/calib/astra_color_640x480.yaml

# Perception: runs once per service call, publishes ~/poses, ~/pick_pose, ~/debug_image
ros2 launch ar4_perception pipeline.launch.py
ros2 service call /ar4_pipeline/detect std_srvs/srv/Trigger
```

The MKS drivers must be configured first (mode SR_CLOSE on J1, J2, J3, J5, J6 and SR_vFOC on J4; address 1–6; limit-switch homing).
`backend:=mks` checks this and refuses to start otherwise. See VAN_HANH.md §2, and §7 for calibration:
joint zeros, camera intrinsics, camera pose, and hand-eye. Hand-eye uses only the MoveIt calibration plugin
(`handeye_rviz.launch.py`).

## Tests (no robot)

```bash
scripts/test_ar4_hardware.sh                       # ar4_hardware with the mock backend
colcon test --packages-select ar4_hardware ar4_perception annin_ar4_moveit_config && colcon test-result --verbose
python3 scripts/test_mks_rs485.py                  # MKS packet codec
```

## Status (2026-12-09)

- **Arm:** homing of all six joints, MoveIt planning and execution on the real robot. The JTC streams
  position + velocity; stops overshoot about 0.03° on average (J2) and end within 0.1° of the goal.
- **Perception:** live scene with 4 boxes: all 4 poses in 10/10 runs, 410–580 ms. On 100 synthetic scenes
  the right box is picked in 98; pose error p90 is 1.56 mm / 1.09°.
- **Not done:** suction gripper and its TCP, the pick-and-place state machine, and a node that consumes
  `pick_pose`.
- **Known limits:**
  - Hand-eye calibration does not reach its acceptance threshold because of J5 belt backlash
    (~14° by hand) and the J5 zero. The camera pose comes from the bin geometry (`data/calib/camera_world.yaml`).
  - The RS485 bus occasionally goes silent (stale fault). Robot planning uses 15°/s (since 2026-12-15;
    was 30) and 10°/s² (since 2026-12-14; 7.5 on 2026-12-13; was 15) with a trapezoidal profile.
