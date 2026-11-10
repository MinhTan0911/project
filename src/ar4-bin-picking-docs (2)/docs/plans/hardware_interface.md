# Hardware interface and task FSM

## Scope / gates
Own ar4_hardware and narrowly named firmware files; FSM in ar4_task. Inspect the actual
AR4 driver fork before adapting; this documentation workspace contains no verified driver.
Host↔Teensy transport and Teensy↔MKS ServoD are separate protocols. Neither packet map
is supplied. Ask for both specifications and selected MKS model/firmware before live
packet implementation. Never infer protocol from another MKS product name.

## Required protocol checklist
Transport: physical link, baud, framing, endianness, escaping, maximum packet size,
message types/lengths, checksum definition and coverage, addresses/broadcast rules.
Semantics: sequence/ACK/NACK, duplicate handling, retry idempotence, boot/session ID,
position units, timestamp/clock mapping, velocity units, feedback rate and validity,
driver fault registers, command queue depth, deadline/expiry, home/enable/stop/reset.
Mechanics: joint order/sign/zero, gearing, encoder counts, J5 linkage function and
valid range, homing switches, travel/velocity/acceleration limits, braking/hold policy.
Suction: valve commands, sensor units/threshold/hysteresis, seal/release time and
behavior during communication/power loss. All are measured/spec-sourced values.

## Mode A plugin design (requires confirmation)
SystemInterface exports position command and measured position state for six joints;
velocity state only if measured or derived with a documented filter. No fabricated
position feedback. JTC owns ROS trajectory sampling; Teensy interpolates successive
joint setpoints within bounded timing/limits; inner driver control remains on MKS.
A separate transport worker parses bytes, validates frames and updates a fixed-size
state snapshot. read() copies latest valid measured state; write() enqueues bounded
setpoints. No blocking serial reads, dynamic allocation, unbounded locks/retries or
verbose logs in control loop. Control frequency and bus throughput must be measured.

Lifecycle: configure opens/checks identity/protocol; activate requires fresh joint
state, homing/limits and controller mode; initialize command from measured state to
avoid a jump. Deactivate requests specified controlled stop/hold. Cleanup releases
resources. Error returns and controller-manager behavior are tested on installed Jazzy.
Firmware watchdog acts independently of host; return_type::ERROR alone cannot stop
physical motion. Stop behavior for gravity-loaded axes must preserve support/braking.
Do not reconnect and replay old motion automatically. New session invalidates queues.

## Fault matrix
| Fault | Required response |
|---|---|
| Corrupt/partial frame | resynchronize bounded parser; never apply partial state |
| Duplicate/out-of-order sequence | reject or acknowledge per protocol; no duplicate movement |
| NACK or driver fault | latch error; cancel task and issue defined stop/hold |
| Feedback stale / cable unplug | host error + independent firmware watchdog |
| Queue full / expired command | reject motion; no silent backlog |
| Reboot / clock reset | invalidate session, commands and calibration-dependent task state |
| Vacuum lost while carrying | tested hold/recovery policy; never blindly release |

## Parameters
serial_device via stable device identity; baud and timeout REQUIRED from protocol.
control_rate_hz, feedback_timeout_ms, watchdog_ms, max_queue_depth, max_tracking_error_rad,
CRC settings and retry counts are not guessed defaults. Budget serialized request+
response bytes including line framing and turnaround against polling all six drivers.
Set feedback timeout from measured worst-case latency with margin; watchdog bounded
by allowable motion excursion. No generic timeout is a proven safe-stop time.

## Phases and acceptance
H0 Record protocol + Mode A/B decision + joint conversion table. Until then implement
only a transport-independent state machine and deterministic simulated transport.
H1 Plugin against mock transport: activation cannot jump; read returns actual simulated
feedback, not command echo; latency/drop/error injection enters defined fault state.
H2 Real parser/codec only with spec: byte-exact golden request/reply vectors, partial
frames, invalid length/checksum, sequence wrap and NACK. No wire-byte placeholders.
H3 Bench transport/firmware: prove session handling, bounded queues and watchdog with
cable drop; validate joint conversion and J5 inverse over its full permitted domain.
H4 Qualified low-speed single-joint then coordinated tests: measured tracking error,
stop/hold, homing, cancel and suction faults. Record evidence before static pick gate.
H5 FSM integration: Idle→Scan→ComputePose→PlanPath→Pick→Place, plus Fault/Cancelled;
use an explicit state-transition table in a lifecycle-managed coordinator as proposed
baseline. Confirm preference before adding BehaviorTree.CPP dependency. Bounded retries;
no retries of non-idempotent motion without verified state and a new plan.

## Jazzy/API and tests
Inspect installed SystemInterface headers for on_init/export/read/write signatures;
Jazzy ros2_control APIs evolve within distro. Humble/Iron snippets are not authoritative.
Use pluginlib load/lifecycle test and mock controller integration; codec unit/fuzz tests
only after protocol exists. Firmware and hardware checks are separate from colcon unit
success. Reference official Jazzy docs in sources.md; record exact installed versions.
