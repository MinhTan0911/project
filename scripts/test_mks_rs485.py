#!/usr/bin/env python3
"""Hardware-free self-check for scripts/mks_rs485.py (checksums from the MKS RS485 manual V1.0.6)."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mks_rs485 import Bus, FakeSerial, MksError, be, frame, param_payloads, parse_config, speed_bytes  # noqa: E402

H = bytes.fromhex
# Manual examples: frame without CRC -> expected CRC.
for body, crc in [("01 80 00", 0x7B), ("01 47", 0x42), ("01 48", 0x43), ("01 F6 01 40 02", 0x34),
                  ("01 FD 01 40 02 00 00 FA 00", 0x35), ("01 FE 02 58 02 00 00 40 00", 0x95),
                  ("01 FE 02 58 02 FF FF C0 00", 0x13), ("01 F4 02 58 02 00 00 40 00", 0x8B),
                  ("01 F5 02 58 02 FF FF C0 00", 0x0A)]:
    b = H(body)
    assert frame(b[0], b[1], b[2:])[-1] == crc, body

# Motion encoders reproduce the manual frames.
assert frame(1, 0xF6, speed_bytes(320, 2, ccw=False)) == H("FA 01 F6 01 40 02 34")
assert frame(1, 0xF6, speed_bytes(320, 2, ccw=True)) == H("FA 01 F6 81 40 02 B4")
assert frame(1, 0xF5, speed_bytes(600, 2) + be(-0x4000, 4, True)) == H("FA 01 F5 02 58 02 FF FF C0 00 0A")
for bad in [(3001, 2), (10, 256), (-1, 0)]:
    try:
        speed_bytes(*bad)
        raise AssertionError(bad)
    except MksError:
        pass

# Read-back of manual default table through the fake bus (57D at addr 2, 28D at addr 4).
bus = Bus(FakeSerial())
c = bus.read_config(2)
assert (c["mode"], c["ma"], c["mstep"], c["hmspeed"], c["retvalue"], c["hmma"], c["addr"]) == (2, 3200, 16, 60, 0x2000, 800, 2), c
assert bus.read_config(4)["ma"] == 600
s = bus.read_status(3)
assert s["run"] == 1 and s["encoder"] == 3000
try:
    bus.read_config(9)  # no such driver -> timeout, not a guess
    raise AssertionError
except MksError:
    pass
try:
    parse_config(bytes(33))
    raise AssertionError
except MksError:
    pass


class Noisy(FakeSerial):  # late "move complete" frame + garbage before the real reply
    def write(self, b):
        super().write(b)
        self.out = H("FB 02 F4 02 F3") + b"\x00\xfb" + self.out


assert Bus(Noisy()).read_config(2)["ma"] == 3200

# Grouped writes: one frame per command, siblings included, 0_Mode keeps zero (2), addr/baud last.
p = param_payloads({"ma": 1000, "hmtrig": 1, "hmdir": 0, "hmspeed": 60, "endlimit": 1,
                    "zmode": 1, "zspeed": 2, "zdir": 1, "addr": 7, "baud": 6})
assert p == [(0x83, H("03 E8")), (0x90, H("01 00 00 3C 01")), (0x9A, H("01 02 02 01")),
             (0x8B, H("07")), (0x8A, H("06"))], p
assert param_payloads({"g0en": 1, "perr": 1, "perr_tim": 100, "perr_cnt": 28000}) == [(0x9D, H("03 00 64 6D 60"))]
try:
    param_payloads({"hmtrig": 1})  # sibling fields of cmd 90 missing
    raise AssertionError
except MksError:
    pass
assert [ok for _, ok in bus.write_params(1, {"ma": 1200})] == [True]
print("mks_rs485 self-check: OK")
