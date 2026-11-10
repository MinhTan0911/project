# Verification record — 2026-10-02

## Completed scope

Mock-qualified PC/JTC → ros2_control plugin → framed USB simulator → shared Teensy
bridge → delayed simulated MKS drivers. Shared firmware compiles for Teensy 4.1
with an explicitly inert real-driver backend. Actual robot control is not enabled.

All implementation is in `/home/tan/f_project`. The old `/home/tan/project`
workspace was read for driver behavior, pin wiring and configuration provenance;
no old files were edited. No flash, homing, device access or robot movement occurred.

## Environment

- Ubuntu / ROS 2 Jazzy installed locally.
- hardware_interface and controller_manager: 4.48.0.
- joint_trajectory_controller and joint_state_broadcaster: 4.42.1.
- Arduino CLI 1.5.1 extracted from the user's existing Arduino IDE AppImage.
- PJRC Teensy core 1.62.0; Teensy compiler package 15.2.1; target `teensy:avr:teensy41`.
- Toolchain install isolated in `/tmp/ar4-ide-toolchain`; existing IDE configuration unchanged.

## Commands and observed results

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select ar4_hardware --cmake-args -DBUILD_TESTING=ON
./scripts/test_ar4_hardware.sh
```

Build passed with no package compilation warnings. **17 C++ unit tests passed**.
**Six independent JTC integration scenarios passed**, each also checking clean
controller-manager process exit. Colcon's aggregate reports **36 tests, 0 errors,
0 failures, 0 skipped** because it counts seven CTest wrappers in addition to
17 unit cases and 12 launch-test cases. This is not 36 independent scenarios.

Unit coverage: CRC golden vector and byte order; fragmented/corrupt/timed-out
frames; 100,000 deterministic noise bytes; linear/reversed/nonlinear conversion;
NaN/out-of-range mapping; session/sequence fences, duplicate HELLO and sequence
wrap; command expiry and device clock wrap; motor dynamics; missing-driver
feedback; local limits/E-stop; independent host-loss watchdog; bus failure without
stop confirmation; reboot/reconnect; inert unverified backend; measured stop
confirmation; latest-unsent replacement and discarding pending motion on stop.

Each integration run verifies:

1. Plugin loads through controller_manager at 60 Hz, JSB and position-only JTC activate.
2. Nonzero startup positions are held without an activation jump:
   [0.1,-0.1,0.2,-0.2,0.15,-0.15] rad (synthetic fixture values).
3. A two-second trajectory to 0.3 rad succeeds with intermediate measured positions
   and nonzero measured-derived velocities, plus six monitoring statuses.
4. A second trajectory is interrupted by one injected fault: E-stop, USB loss,
   driver 3 timeout, bridge restart, joint 2 limit, or whole RS485 bus loss.
5. Controller reports interruption rather than success; diagnostics expose fault
   and disarmed/unknown state. Lost bus/feedback never claims confirmed stop.
6. Reconnect remains faulted and does not resume the trajectory.

Results: `build/ar4_hardware/test_results/ar4_hardware/*.xml`.
Logs: `build/ar4_hardware/launch_test/test_jtc_*.txt`.
For example, E-stop causes bridge fault 7 and controller_manager deactivates
both joint_state_broadcaster and joint_trajectory_controller after read ERROR.

Initial test failures exposed and resolved unsigned timestamp-age underflow,
Python diagnostic `byte` constants, and mixed publishers on `/diagnostics`.
ROS tests require local DDS sockets: sandbox initially denied sockets; successful
runs used permitted host execution, domain 175 and temporary ROS log/lock paths.
The installed controller_manager emits FIFO scheduling and shutdown statistics/
interface-cleanup messages during fault teardown; process exit tests still pass.
No realtime timing guarantee follows from running these tests on a desktop.

```bash
AR4_ARDUINO_CLI=/tmp/squashfs-root/resources/app/lib/backend/resources/arduino-cli \
AR4_ARDUINO_CONFIG=/tmp/ar4-ide-toolchain/arduino-cli.yaml \
./scripts/build_ar4_firmware.sh
```

Teensy 4.1 build passed. Reported flash: code 13,992 bytes, data 6,088 bytes,
headers 8,588 bytes. RAM1 variables 7,232 bytes; RAM2 variables 12,416 bytes.
The generated Arduino ZIP was checked byte-for-byte against canonical bridge and
protocol headers. Python files compile; shell build/test scripts pass `bash -n`.
A missing Teensy udev-rule warning is unrelated to compilation; no system rule was installed.

Artifact: `firmware/build/ar4_mks_bridge/ar4_mks_bridge.ino.hex`.
SHA-256: `3b7aaf3f30cb833895ad7c00304c081568427f04a6f86f1fdd020c94684c2228`.
This artifact is the **motion-disabled monitor**, not qualified motor firmware.

## Work still gated on physical evidence

No actual USB serial driver/partial-I/O integration or MKS RS485 codec is enabled.
The mock exercises USB bytes in memory; it does not qualify electrical transport,
physical lost-ACK handling, real bus throughput or six-axis synchronization.
The inert firmware does not claim measured MKS positions or successful stops.
PC homing, firmware fault recovery, physical JTC tolerances, real mechanical
conversion (especially J5), actual joint limits and collision geometry are not
provided by the synthetic transport URDF. No brake/power-loss support is implemented.

See [hardware identification](hardware_identification.md) for manufacturer sources
and the minimal information needed to match an actual driver revision. Only after
manuals and captured packets match can a real Bus backend, physical USB worker,
PC homing sequence and bench-qualified parameter set be implemented and tested.
