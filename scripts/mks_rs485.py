#!/usr/bin/env python3
"""MKS SERVO42D/57D/28D/35D RS485 codec + bus (FA/FB protocol, manual V1.0.6).

Source: src/ar4_hardware/docs/vendor/mks_servo_d_rs485_v1.0.6.pdf (Part 4-6).
All six drivers share one daisy-chained RS485 bus; each is reached by its slave address.
The Teensy must be disconnected from the bus while this tool is the master.

CLI:  python3 scripts/mks_rs485.py --port /dev/ttyUSB0 dump [--save out.json]
      python3 scripts/mks_rs485.py --mock dump
"""
import argparse
import json
import sys
import threading
import time

AXES = [  # joint, model, address (user-confirmed 2026-11-10: addr 1..6, 115200)
    ("J1", "42D", 1), ("J2", "57D", 2), ("J3", "42D", 3),
    ("J4", "28D", 4), ("J5", "42D", 5), ("J6", "35D", 6),
]
MAX_MA = {"57D": 5200, "42D": 3000, "35D": 3000, "28D": 3000}
COUNTS_PER_REV = 0x4000  # encoder "addition" units per motor turn (cmd 31 / F4 / F5)
BAUDS = {1: 9600, 2: 19200, 3: 25000, 4: 38400, 5: 57600, 6: 115200, 7: 256000}

MODES = [f"{i} {n}" for i, n in enumerate(["CR_OPEN", "CR_CLOSE", "CR_vFOC", "SR_OPEN", "SR_CLOSE", "SR_vFOC"])]
OFFON = ["0 off", "1 on"]

# Config parameters: key, label, offset in 0x47 data, size, write cmd, choices (list) or (min,max).
# Fields sharing a write cmd are sent together in one frame, in this order.
PARAMS = [
    ("mode", "Mode", 0, 1, 0x82, MODES),
    ("ma", "Work current (mA)", 1, 2, 0x83, (0, 5200)),
    ("hold", "Hold current", 3, 1, 0x9B, [f"{i} {10 * (i + 1)}%" for i in range(9)]),
    ("mstep", "MStep", 4, 1, 0x84, (0, 255)),
    ("en", "En active", 5, 1, 0x85, ["0 L", "1 H", "2 Hold"]),
    ("dir", "Dir", 6, 1, 0x86, ["0 CW", "1 CCW"]),
    ("autosdd", "AutoSDD", 7, 1, 0x87, OFFON),
    ("protect", "Stall protect", 8, 1, 0x88, OFFON),
    ("mplyer", "Mplyer", 9, 1, 0x89, OFFON),
    ("respond", "Respond", 13, 1, 0x8C, OFFON),
    ("active", "Active report", 14, 1, 0x8C, OFFON),
    ("modbus", "MODBUS-RTU", 15, 1, 0x8E, OFFON),
    ("keylock", "Key lock", 16, 1, 0x8F, OFFON),
    ("hmtrig", "HmTrig", 17, 1, 0x90, ["0 Low", "1 High"]),
    ("hmdir", "HmDir", 18, 1, 0x90, ["0 CW", "1 CCW"]),
    ("hmspeed", "HmSpeed (RPM)", 19, 2, 0x90, (0, 3000)),
    ("endlimit", "EndLimit", 21, 1, 0x90, OFFON),
    ("retvalue", "noLimit retValue", 22, 4, 0x94, (0, 0xFFFFFFFF)),
    ("hmmode", "Hm_Mode", 26, 1, 0x94, ["0 limit sw", "1 noLimit"]),
    ("hmma", "Hm_Ma (mA)", 27, 2, 0x94, (0, 5200)),
    ("remap", "Limit remap", 29, 1, 0x9E, OFFON),
    ("zmode", "0_Mode", 30, 1, 0x9A, ["0 Disable", "1 DirMode", "2 NearMode"]),
    ("zspeed", "0_Speed", 32, 1, 0x9A, (0, 4)),
    ("zdir", "0_Dir", 33, 1, 0x9A, ["0 CW", "1 CCW"]),
    ("group", "Group addr", 12, 1, 0x8D, (0, 255)),
    # Written last on purpose: changing these drops communication at the old value.
    ("addr", "Slave addr", 11, 1, 0x8B, (1, 255)),
    ("baud", "Baud", 10, 1, 0x8A, [f"{k} {v}" for k, v in BAUDS.items()]),
]
# Write-only (not in 0x47 readback): cmd 9D, sent together when any is edited.
WRITE_ONLY = [
    ("g0en", "En-trigger zero", 0x9D, OFFON),
    ("perr", "Pos-error protect", 0x9D, OFFON),
    ("perr_tim", "Pos-err time (x15ms)", 0x9D, (0, 65535)),
    ("perr_cnt", "Pos-err count (28000=360°)", 0x9D, (0, 65535)),
]
CONFIG_LEN = 34   # 0x47 data bytes (Byte4..Byte37)
STATUS_LEN = 28   # 0x48 data bytes on the real drivers (manual says 27; see parse_status)
RUN_STATE = {0: "fail", 1: "stop", 2: "accel", 3: "decel", 4: "full speed", 5: "homing/cal"}


class MksError(Exception):
    pass


def checksum(b):
    return sum(b) & 0xFF


def frame(addr, code, data=b""):
    body = bytes([0xFA, addr, code]) + bytes(data)
    return body + bytes([checksum(body)])


def be(value, size, signed=False):
    return int(value).to_bytes(size, "big", signed=signed)


def get(data, off, size, signed=False):
    return int.from_bytes(data[off:off + size], "big", signed=signed)


def parse_config(data):
    if len(data) != CONFIG_LEN:
        raise MksError(f"0x47 reply has {len(data)} data bytes, manual V1.0.6 says {CONFIG_LEN}: {data.hex(' ')}")
    return {k: get(data, off, size) for k, _, off, size, _, _ in PARAMS}


def parse_status(data):
    # Bench 2026-11-10 (all 6 drivers): 0x48 has 28 data bytes and single cmd 3B answers 2 bytes ("02 02"),
    # manual says 27 / 1. Fields d0..d24 matched cmds F1/31/32/33/34/35/39/3A byte-for-byte; d25 = 0_status,
    # d26 = protect (confirmed: J2 stall-protect 3E=01 showed d26=1), d27 = extra 3B byte.
    if len(data) not in (27, 28):
        raise MksError(f"0x48 reply has {len(data)} data bytes, expected 27 (manual) or 28 (bench): {data.hex(' ')}")
    return {
        "run": get(data, 0, 1), "encoder": get(data, 1, 6, True), "rpm": get(data, 7, 2, True),
        "pulses": get(data, 9, 4, True), "io": get(data, 13, 1), "raw": get(data, 14, 6, True),
        "error": get(data, 20, 4, True), "en": get(data, 24, 1), "zero": get(data, 25, 1),
        "protected": get(data, 26, 1),
    }


def param_payloads(values):
    """{key: int} (full set incl. siblings) -> [(cmd, data)] for every cmd touched by values."""
    out, seen = [], set()
    if {"g0en", "perr", "perr_tim", "perr_cnt"} <= values.keys():
        out.append((0x9D, bytes([(values["g0en"] << 1) | values["perr"]])
                    + be(values["perr_tim"], 2) + be(values["perr_cnt"], 2)))
    for key, _, _, size, cmd, _ in PARAMS:
        if key in values and cmd not in seen:
            seen.add(cmd)
            fields = [(k, s) for k, _, _, s, c, _ in PARAMS if c == cmd]
            missing = [k for k, _ in fields if k not in values]
            if missing:
                raise MksError(f"cmd {cmd:02X} needs {missing} too")
            if cmd == 0x9A:  # "Set 0" = 2: keep the stored zero
                data = bytes([values["zmode"], 2, values["zspeed"], values["zdir"]])
            else:
                data = b"".join(be(values[k], s) for k, s in fields)
            out.append((cmd, data))
    return out  # addr/baud come last because PARAMS lists them last


def speed_bytes(rpm, acc, ccw=None):
    rpm, acc = int(rpm), int(acc)
    if not 0 <= rpm <= 3000 or not 0 <= acc <= 255:
        raise MksError("speed 0..3000 RPM, acc 0..255")
    if ccw is None:  # F4/F5/FE: plain uint16 speed
        return be(rpm, 2) + bytes([acc])
    return bytes([(0x80 if ccw else 0) | (rpm >> 8), rpm & 0xFF, acc])  # F6/FD: dir bit + 12-bit speed


class Bus:
    """One RS485 master. Thread-safe: requests are serialized by a lock."""

    def __init__(self, ser, log=None):
        self.ser, self.log, self.lock = ser, log or (lambda s: None), threading.Lock()

    @classmethod
    def open(cls, port, baud=115200, log=None):
        import serial
        return cls(serial.Serial(port, baud, timeout=0.01), log)

    def close(self):
        with self.lock:  # GUI reconnect closes while the worker may be mid-read (fd -> None)
            self.ser.close()

    def request(self, addr, code, data=b"", reply_len=1, timeout=0.15):
        """Send one frame, return reply data bytes. Broadcast (0) / no reply -> raise."""
        out = frame(addr, code, data)
        log = self.log if code != 0x48 else (lambda s: None)  # live status polling would flood the log
        with self.lock:
            self.ser.reset_input_buffer()
            self.ser.write(out)  # one write: manual forbids gaps inside a frame
            log(f"TX {out.hex(' ')}")
            need, buf, end = 4 + reply_len, b"", time.monotonic() + timeout
            while time.monotonic() < end:
                buf += self.ser.read(64)
                # Skip unrelated frames (e.g. late "move complete" reports) by matching header + checksum.
                for i in range(len(buf) - need + 1):
                    f = buf[i:i + need]
                    if f[0] == 0xFB and f[1] == addr and f[2] == code and checksum(f[:-1]) == f[-1]:
                        log(f"RX {f.hex(' ')}")
                        return f[3:-1]
            log(f"RX timeout addr {addr} cmd {code:02X} got [{buf.hex(' ')}]")
            raise MksError(f"addr {addr}: no valid reply to {code:02X}" + (f" (got {buf.hex(' ')})" if buf else ""))

    def status_cmd(self, addr, code, data=b""):
        return self.request(addr, code, data)[0]

    def read_config(self, addr):
        return parse_config(self.request(addr, 0x47, reply_len=CONFIG_LEN))

    def read_status(self, addr):
        return parse_status(self.request(addr, 0x48, reply_len=STATUS_LEN))

    def write_params(self, addr, values):
        """Returns [(cmd, ok)]. ok means the driver answered status 1."""
        return [(cmd, self.status_cmd(addr, cmd, data) == 1) for cmd, data in param_payloads(values)]

    def stop(self, addr):
        return self.status_cmd(addr, 0xF7) == 1


class FakeSerial:
    """In-memory drivers with manual default parameters, for --mock and tests.
    shortcut: writes are acknowledged but not stored; enough for UI preview and codec tests."""

    DEFAULT_MA = {"57D": (3200, 800), "42D": (1600, 400), "35D": (800, 200), "28D": (600, 200)}

    def __init__(self, axes=AXES):
        self.out = b""
        self.cfg = {}
        for _, model, addr in axes:
            ma, hm = self.DEFAULT_MA[model]
            self.cfg[addr] = dict(mode=2, ma=ma, hold=4, mstep=16, en=0, dir=0, autosdd=0, protect=0, mplyer=1,
                                  baud=6, addr=addr, group=0, respond=1, active=1, modbus=0, keylock=0, hmtrig=0,
                                  hmdir=0, hmspeed=60, endlimit=0, retvalue=0x2000, hmmode=0, hmma=hm, remap=0,
                                  zmode=0, zspeed=2, zdir=1)

    def reset_input_buffer(self):
        self.out = b""

    def close(self):
        pass

    def write(self, b):
        addr, code = b[1], b[2]
        if addr not in self.cfg:
            return
        if code == 0x47:
            data = bytearray(CONFIG_LEN)
            for k, _, off, size, _, _ in PARAMS:
                data[off:off + size] = be(self.cfg[addr][k], size)
            data[31] = 0xFF
        elif code == 0x48:
            data = bytes([1]) + be(addr * 1000, 6) + bytes(STATUS_LEN - 7)
        else:
            data = b"\x01"
        r = bytes([0xFB, addr, code]) + bytes(data)
        self.out += r + bytes([checksum(r)])

    def read(self, n):
        r, self.out = self.out[:n], self.out[n:]
        return r


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--mock", action="store_true")
    ap.add_argument("cmd", choices=["dump"])
    ap.add_argument("--save")
    a = ap.parse_args()
    bus = Bus(FakeSerial()) if a.mock else Bus.open(a.port, a.baud)
    result = {}
    for joint, model, addr in AXES:
        try:
            result[joint] = {"model": model, "addr": addr, "config": bus.read_config(addr),
                             "status": bus.read_status(addr)}
        except MksError as e:
            result[joint] = {"model": model, "addr": addr, "error": str(e)}
    print(f"{'param':22}" + "".join(f"{j:>10}" for j, _, _ in AXES))
    for k, label, *_ in PARAMS:
        print(f"{label:22}" + "".join(f"{result[j].get('config', {}).get(k, '-'):>10}" for j, _, _ in AXES))
    for k in ["run", "encoder", "rpm", "error", "en", "protected"]:
        print(f"{'status.' + k:22}" + "".join(f"{result[j].get('status', {}).get(k, '-'):>10}" for j, _, _ in AXES))
    for j, r in result.items():
        if "error" in r:
            print(f"{j}: {r['error']}", file=sys.stderr)
    if a.save:
        with open(a.save, "w") as f:
            json.dump(result, f, indent=1)
        print(f"saved {a.save}")


if __name__ == "__main__":
    main()
