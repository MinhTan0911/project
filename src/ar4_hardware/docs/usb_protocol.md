# AR4 USB bridge protocol v1

> **Status 2026-11-25 (user decision):** design A (Teensy runs this bridge) was dropped and
> archived. These frames and `Bridge` now run only inside the PC process (`System` worker) as
> the supervision layer for both backends; nothing below goes over the wire. The Teensy runs
> `tests/mks_passthrough`, and MKS RS485 is implemented in `mks_bus.hpp`/`mks_codec.hpp`.
> Statements below that MKS commands are unimplemented are historical.

This is a **new PC–Teensy contract defined by this project**, not an MKS protocol.
`protocol.hpp` and `bridge.hpp` are the canonical implementation shared by host,
mock and Arduino library. MKS register addresses, checksums, baud and commands
remain unimplemented pending exact manuals and captures. No MKS wire bytes are
inferred from product names or V1.0/V1.1/V1.2 labels.

## Transport and framing

USB CDC `Serial`; nominal Arduino baud 115200 does not select RS485 baud.
Every frame is exactly 132 + 4 + 16 = 152 bytes, no escaping and no variable length allocation.
All integers and binary64 values are little endian. Doubles must be finite;
encoder counts must fit exactly within binary64's integer range if count units
are selected during real-driver qualification. A frame is not a packed C struct.

| Byte offset | Size | Meaning |
|---|---:|---|
| 0 | 2 | Magic A4 41 (USB only) |
| 2 | 1 | Protocol version 1 |
| 3 | 1 | Message type |
| 4 | 4 | Host-generated, nonzero session |
| 8 | 4 | Sequence |
| 12 | 4 | Device-clock deadline in commands; device uptime ms in feedback |
| 16 | 132 | Payload; unused bytes emitted as zero |
| 148 | 4 | CRC-32/ISO-HDLC over bytes 0–147 |

CRC: reflected polynomial `0xEDB88320`, initial `0xFFFFFFFF`, final XOR
`0xFFFFFFFF`; `123456789` yields `0xCBF43926`. Magic/version/type/CRC are checked
before dispatch. The bounded parser resynchronizes by sliding past invalid bytes;
partial frames expire after an inter-byte gap greater than 50 ms. Invalid frames
produce no command or ACK, so an armed device eventually expires its last command.
No more than 128 RX bytes are processed per firmware loop iteration. TX retains a
single frame and writes only available USB buffer space; limits/watchdog continue
running even if the host stops draining TX. No blocking serial read or flush.

## Message semantics

| Type | Value | Payload |
|---|---:|---|
| HELLO | 1 | Empty; sequence must be 0 |
| ARM | 2 | Empty; requires measured, fresh, homed, fault-free state |
| SETPOINT | 3 | Six binary64 motor targets, offsets 0,8,16,24,32,40; six binary64 motor speeds (units/s, from the trajectory), offsets 48..88 |
| STOP | 4 | Empty; requests bus stop, never asserts physical stop completion |
| FEEDBACK | 5 | Layout below |
| ACK | 6 | Empty; same sequence as request |
| NACK | 7 | Byte 0: error code; same sequence as request |

HELLO disarms and requests stop. It never clears E-stop, limit, homing or fault
state. A repeated HELLO with the current session does **not** reset the sequence
fence. Changing an established session is rejected and latches a session fault.
This development bridge permits one session per boot; intentional reinitialization
creates a new device instance in mock. Physical recovery/re-homing procedures
must be qualified separately; this firmware has no fault-reset or homing command.
Do not reboot a loaded arm as a software recovery procedure.

After HELLO, request sequences must strictly increase. Duplicate/out-of-order
commands are rejected, without duplicate motion. Sequence wrap requires an
explicitly reinitialized device/session; it is not silently treated as a new
command. Feedback has its own increasing sequence. A reboot starts with session
0 and unarmed state; old-session commands are rejected. Host never reconnects,
re-handshakes or replays motion automatically. This is accidental-replay protection,
not authentication against hostile senders.

ARM and SETPOINT require `0 < deadline - device_now <= 100 ms`, with modular
32-bit clock arithmetic. Host computes deadline from its last received device
clock sample plus 80 ms, rejects commands older than 50 ms in the host mailbox,
and never extends a deadline merely because transmission was delayed. Feedback
age above 100 ms faults the host; invalid/error/stale joint feedback faults an
armed bridge. Device independently requests stop when its accepted deadline is
reached or 150 ms have elapsed without an accepted command. STOP is permitted
without a deadline in the current session. These are **mock/development values**,
not certified hardware stop times. Before hardware operation they must be set
from measured latency and allowed motion excursion.

The host validates response session and ACK sequence, and latches NACKs. Mock
request/reply delivery is synchronous inside the dedicated worker; physical USB
partial I/O and lost-ACK timing are not qualified by this mock. The worker makes
at most two STOP attempts per fault episode and reports confirmation separately.
Motion commands are never retried; the latest controller sample replaces unsent
work. Read/write use try-locks and nonblocking interface access; a contended cycle
can be skipped. Communications and watchdogs do not wait for the ROS control loop.

## Feedback payload (offsets relative to byte 16)

For joint `i=0..5`, record starts at `15*i`:

| Record offset | Size | Meaning |
|---|---:|---|
| 0 | 8 | Unwrapped motor encoder value, not the target |
| 8 | 4 | Device acquisition timestamp in ms (coarse; velocity uses the us stamp below) |
| 12 | 2 | Per-driver fault; nonzero means invalid for control |
| 14 | 1 | Encoder sample valid (0/1) |

Per-joint sample time in us (u32, PC clock, wraps ~71 min) at payload offset `108 + 4*i`; 0 = not measured (mock). Velocity uses it when both samples carry it.

| Payload offset | Size | Meaning |
|---|---:|---|
| 90 | 1 | Limit mask; bit 0=J1 through bit 5=J6, HIGH means pressed |
| 91 | 1 | E-stop asserted |
| 92 | 1 | Homed |
| 93 | 1 | Armed |
| 94 | 1 | Latched bridge fault |
| 95 | 1 | Stop confirmed by bus feedback; unknown/unverified means 0 |
| 96 | 4 | Last consumed request sequence (including a rejected request) |
| 100 | 8 | Reserved |
| 108 | 24 | Per-joint sample time in us, u32 x 6 (see above) |

Host derives velocity from successive **per-joint acquisition timestamps**, not
ROS cycle duration or repeated feedback frames. No additional velocity filter is
applied. Invalid feedback never overwrites published joint state. Diagnostics
show stale acquisition age, invalid bits, per-driver errors, and last observed
state; armed becomes `unknown` after link freshness expires.

Fault codes: 0 none; 1 session; 2 sequence; 3 expired; 4 invalid; 5 not_ready;
6 limit; 7 estop; 8 stale; 9 host_timeout; 10 unverified; 11 driver.
Per-driver fault words currently describe mock/protocol faults, **not raw MKS
fault-register layouts**. Real mapping requires the exact firmware specification.

## Motor conversion and mechanics

ROS commands/states are joint radians. `Conversion` maps calibrated, strictly
monotonic joint-radian and motor-unit tables in both directions; increasing and
decreasing motor directions and offsets are supported, extrapolation/NaN rejected.
Two points represent linear gearing. J5 must use its validated screw/linkage curve,
with sufficient measured points and an interpolation error bound over the allowed
range. Real tables are not supplied. Mock uses 1000 motor units per radian.

The mks backend's parameters live in `config/mks_mk3.yaml` (the old
`physical_calibration.yaml` checklist was archived with design A). The old STEP/DIR `steps_per_deg`, AS5600 signs and old homing
logic are not MKS encoder conversion. Limit hit blocks **all** motion and latches
fault; no automatic limit backoff, homing or E-stop reset is implemented.
