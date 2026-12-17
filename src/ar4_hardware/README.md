# AR4 MKS hardware interface (`ar4_hardware/MksSystem`)

PC owns IK/FK, MoveIt planning, JTC sampling, motor-unit conversion **and the MKS RS485
codec** (decision 2026-11-10). Teensy is a byte passthrough with local safety
(`tests/mks_passthrough`: E-stop, host-silence watchdog, USB close → F7 to all drivers,
latched). MKS owns its motor loop and the homing switches. No Teensy IK/PID/planner.

Backends (hardware param `backend`):
- `mock` (default): simulated drivers, no I/O.
- `mks`: real bus, `include/ar4_hardware/mks_bus.hpp`. On configure it checks every driver
  (SR_CLOSE or SR_vFOC, MStep 16/32/64 or 128 (speed unit 1/8 rpm, converted here), HmSpeed within `max_rpm`, Respond on, **Active off**, Hm_Mode limit sw, HmTrig High (NC switches: COM→IN_1, NC→EGND), EndLimit off — refuses otherwise),
  then **homes each joint** (0x91) in `home_order`, backs it off 3° from the switch and leaves it
  there (Annin-like; joint = home_deg ∓ 3°). MoveIt/RViz start only after the controllers are up
  (homing done), so the model never shows a stale pose. A joint left out of `home_order` is **skipped**: never addressed (no config check,
  no F5/F7 from the PC), reported at 0 and simply mirroring its commands — RViz shows it moving
  while the real joint does not. The axis direction is measured while homing. Streaming uses F5 (absolute axis,
  real-time update) + 0x31 encoder reads, one request at a time; while streaming an axis whose encoder
  sample is < 40 ms old gets only its F5 (more setpoints per second). The JTC sends position + velocity:
  the F5 target leads the position by velocity × 0.15 s (never past where a decelerating move stops,
  v²/2|a|) and its speed is the velocity plus a position
  correction (no speed estimated from past commands: that overshot every stop, 2026-12-09). The correction is slow
  while travelling (0.5 s, so the speed stays steady) and fast near the stop and while holding (0.1 s). Parameters:
  `config/mks_mk3.yaml` (ratios from the Annin step sheet; home angles from upstream mk3;
  speeds conservative, untuned). Test without hardware: `scripts/mks_sim.py`.

```bash
ros2 launch annin_ar4_moveit_config demo.launch.py backend:=mks   # REAL ARM: homes on start
```

Teensy passthrough trips (F7 to all, latched until E-stop released + port reopened) on E-stop,
or within 2 s of a motion frame on USB close / 250 ms host silence. `scripts/mks_tool.py` only
polls with **Live** ticked: jog with Live on, or the watchdog stops the jog after 0.25 s.
Homing aborts on a stall before the switch (< 1 s), a stop near axis 0 with no switch evidence
(IN_1 rising or the driver's reset from away), a reversal > 1/4 turn not explained by starting on the
switch, a configured-sign mismatch, a stall while backing off, no motion or timeout, and then stops
every axis (F5 speed 0).
While streaming, a joint whose encoder lags the latest setpoint by more than `follow_deg`
(5° first-run, untuned) latches fault `following` (12); Bridge then stops every axis.
The arm has **no brakes** (user, 2026-11-10): an axis that releases (F7?, power loss) lets J2/J3 fall.

Not yet verified on the robot: whether F7 holds or releases the shaft, switch wiring per joint, home angles/directions vs RViz,
gravity on J2/J3 during homing, tuning of max_rpm/acc, tracking error under load. The legacy
128-byte USB protocol / `Bridge` remain in-process (mock and mks); the old Teensy bridge
firmware, J1 bench, `verification.md` and `physical_calibration.yaml` (design A) were removed
2026-11-25; they remain in git history.

```bash
cd /home/tan/f_project
source /opt/ros/jazzy/setup.bash
colcon build --packages-select ar4_hardware --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
ros2 launch ar4_hardware mock.launch.py
```

Full arm (Annin mk3 URDF + MksSystem mock) with MoveIt, custom IK and RViz:

```bash
ros2 launch annin_ar4_moveit_config demo.launch.py   # use_rviz:=false for headless
```

Its description is `urdf/ar4_mks.urdf.xacro` (joint limits from `annin_ar4_description/config/mk3.yaml`).

`config/mock.urdf` is a transport fixture with synthetic geometry, NOT an AR4 collision or
kinematic model. The mk3 arm URDF above is Annin CAD geometry, not measured/calibrated on this robot.
Joints remain joint_1 through joint_6; JTC exposes FollowJointTrajectory.
`/joint_states` is simulated measured position/derived velocity. `/diagnostics`
reports tracking error, acquisition age, per-driver validity/fault, limits,
E-stop, armed state and freshness-qualified stop confirmation at 10 Hz.
All constants in the mock (1000 units/rad, +/-3.2 rad, 1 rad/s, 4 rad/s²,
2 ms poll replies, 10 ms setpoint latency, initial positions
[0.1, -0.1, 0.2, -0.2, 0.15, -0.15] rad) are synthetic, not hardware estimates.

Fault injection (mock only; node name visible with `ros2 node list`):

```bash
ar4_fault_topic="$(ros2 topic list | rg '/mock_fault$')"
ros2 topic pub --once "$ar4_fault_topic" std_msgs/msg/String '{data: estop}'
```

Other values: usb_disconnect, driver_3_timeout, restart, limit_2, bus_down,
reconnect. Errors latch. Reconnect never resumes; explicitly stop controllers,
cleanup/configure hardware and activate with a NEW trajectory. Reconfigure creates
a new simulated device; this is NOT an E-stop reset procedure for physical hardware.
No software here prevents gravity drop after power loss. Brake work is deferred.

See [USB protocol](docs/usb_protocol.md).

## Compatibility and migration

Built against installed ROS 2 Jazzy `hardware_interface`/`controller_manager`
4.48.0. Uses `on_init(HardwareComponentInterfaceParams)`, framework-managed
state/command handles and the hardware component node for diagnostics. The old
`on_init(HardwareInfo)` and hand-exported interface examples used by the old driver
are deprecated in this installed release. Earlier Jazzy packages as well as
Humble/Iron require an explicit port; the CMake/package minimum version prevents
silent use of incompatible APIs.

Reference inspected read-only:
`/home/tan/project/ros2_pj/src/ar4_ros_driver/annin_ar4_driver/` and
`/home/tan/project/ar4_teensy_as5600_pid_integration/firmware/AR4_teensy_as5600_pid/`.
The old driver was not present in this workspace. Its names and 60 Hz starting
rate are retained in a new plugin; serial protocol, activation behavior and units
were replaced. No old workspace files were edited. The old automatic E-stop reset,
calibration-on-init and simulation-loosened 0.8 rad path tolerances are not carried
over. `controllers_mock.yaml` is exclusively a mock configuration; there is no
physical controller tolerance configuration yet.

The mock fault topic belongs to the hardware node; discover the exact name using
`ros2 topic list | grep mock_fault` if the node gets a different prefix. Monitoring
subscribers must select `ar4/mock/joint_*` statuses: controller_manager also
publishes unrelated messages on `/diagnostics`.

Run all unit/integration tests after building with BUILD_TESTING=ON:

```bash
./scripts/test_ar4_hardware.sh
```

This uses ROS domain 175 and temporary ROS log/lock directories. It needs local
DDS sockets and runs no hardware I/O.

API reference: [Jazzy hardware components](https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/writing_new_hardware_component.html).
