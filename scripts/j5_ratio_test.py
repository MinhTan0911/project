#!/usr/bin/env python3
"""J5 gear-ratio check: moves the J5 motor in fixed steps (F4 relative) and asks for the measured joint angle.

  python3 scripts/j5_ratio_test.py --port /dev/ttyACM0      # real driver (close mks_tool.py first)
  python3 scripts/j5_ratio_test.py --mock                    # simulated driver, no hardware
  python3 scripts/j5_ratio_test.py --selftest

Before each step it waits until the motor has stopped, then you type the angle read on the inclinometer.
ratio = motor degrees (encoder) / joint degrees. Positive steps move J5 away from its switch
(bench 2026-11-11: encoder increases away from the switch).
Safety: Ctrl-C, a stall/timeout or a driver protect flag sends F7 (stop) to J5. Expect 9.837 (Annin table)
or about 10.33 (if the belt adds thickness/2 to the pulley radius).
"""
import argparse
import statistics
import sys
import time

from mks_rs485 import COUNTS_PER_REV, Bus, FakeSerial, MksError, be, speed_bytes

ADDR = 5
CANDIDATES = {"Annin table (r 12.525)": 9.83711199655303, "r + belt/2 (r 13.15)": 10.328}
TOL = 2 * COUNTS_PER_REV / 360  # arrival tolerance: 2 motor deg (~0.2 joint deg); ratio uses the real encoder


def wait_stopped(bus, addr, target, timeout):
    """Poll 0x48 until the encoder is at target and the motor is still; return the encoder."""
    end, still = time.monotonic() + timeout, 0
    while time.monotonic() < end:
        s = bus.read_status(addr)
        if s["protected"]:
            raise MksError(f"driver protect flag set (status {s})")
        still = still + 1 if s["rpm"] == 0 and abs(s["encoder"] - target) <= TOL else 0
        if still >= 3:
            return s["encoder"]
        time.sleep(0.05)
    raise MksError(f"J5 did not reach {target} within {timeout:.0f}s (last encoder {s['encoder']}, rpm {s['rpm']})")


def move(bus, addr, motor_deg, rpm, acc):
    start = bus.read_status(addr)["encoder"]
    counts = round(motor_deg * COUNTS_PER_REV / 360)
    if bus.status_cmd(addr, 0xF4, speed_bytes(rpm, acc) + be(counts, 4, signed=True)) != 1:
        raise MksError("J5 refused F4")
    timeout = abs(motor_deg) / 360 / rpm * 60 * 2 + 3
    return wait_stopped(bus, addr, start + counts, timeout)


def ratios(rows):
    """rows: [(encoder counts, joint deg)] -> per-step motor deg / joint deg."""
    out = []
    for (e0, a0), (e1, a1) in zip(rows, rows[1:]):
        if a1 == a0:
            raise ValueError("two equal joint angles in a row")
        out.append((e1 - e0) * 360 / COUNTS_PER_REV / (a1 - a0))
    return out


def report(rows):
    r = ratios(rows)
    print("\nstep  motor deg  joint deg   ratio")
    for i, ((e0, a0), (e1, a1)) in enumerate(zip(rows, rows[1:])):
        print(f"{i + 1:4d}  {(e1 - e0) * 360 / COUNTS_PER_REV:9.2f}  {a1 - a0:9.2f}  {r[i]:7.4f}")
    total = (rows[-1][0] - rows[0][0]) * 360 / COUNTS_PER_REV / (rows[-1][1] - rows[0][1])
    spread = statistics.pstdev(r) if len(r) > 1 else 0.0
    print(f"overall ratio {total:.4f}  (per-step spread {spread:.4f})")
    for name, v in CANDIDATES.items():
        print(f"  vs {name}: {v:.4f}  diff {100 * (total - v) / v:+.2f}%")
    return total


def run(bus, steps, step_deg, pre_deg, rpm, acc, read_angle):
    cfg = bus.read_config(ADDR)
    if cfg["mode"] != 5:
        raise MksError(f"J5 mode is {cfg['mode']}, need 5 (SR_vFOC)")
    rows = []
    try:
        if pre_deg:
            print(f"pre-move {pre_deg:+g} motor deg (leave the switch, take up backlash)")
            move(bus, ADDR, pre_deg, rpm, acc)
        enc = bus.read_status(ADDR)["encoder"]
        for i in range(steps + 1):
            a = read_angle(i, enc)
            if a is None:
                break
            rows.append((enc, a))
            if i < steps:
                print(f"step {i + 1}/{steps}: {step_deg:+g} motor deg at {rpm} RPM")
                enc = move(bus, ADDR, step_deg, rpm, acc)
    except BaseException:
        try:
            bus.stop(ADDR)
            print("\nF7 stop sent to J5", file=sys.stderr)
        except MksError as e:
            print(f"\nF7 stop FAILED: {e} -- use the E-stop", file=sys.stderr)
        raise
    if len(rows) < 2:
        print("need at least two readings")
        return None
    return report(rows)


def ask_angle(i, enc):
    while True:
        t = input(f"[{i}] encoder {enc * 360 / COUNTS_PER_REV:10.2f} motor deg -> joint angle (deg, q=quit): ").strip()
        if t.lower() == "q":
            return None
        try:
            return float(t)
        except ValueError:
            print("type a number")


class MovingFake(FakeSerial):
    """FakeSerial whose J5 encoder follows F4 and whose joint turns at `true_ratio`."""

    def __init__(self, true_ratio=9.83711199655303):
        super().__init__()
        self.cfg[ADDR]["mode"] = 5
        self.pos, self.true_ratio = 0, true_ratio

    def write(self, b):
        if b[1] == ADDR and b[2] == 0xF4:
            self.pos += int.from_bytes(b[6:10], "big", signed=True)
        if b[1] == ADDR and b[2] == 0x48:
            r = bytes([0xFB, ADDR, 0x48, 1]) + be(self.pos, 6, signed=True) + bytes(21)
            self.out += r + bytes([sum(r) & 0xFF])
            return
        super().write(b)

    def angle(self, i, enc):
        return -105 + enc * 360 / COUNTS_PER_REV / self.true_ratio


def selftest():
    for true in (9.83711199655303, 10.328):
        fake = MovingFake(true)
        got = run(Bus(fake), 4, 360, 90, 20, 2, fake.angle)
        assert abs(got - true) < 1e-6, (got, true)
    assert abs(ratios([(0, 0.0), (COUNTS_PER_REV, 36.6)])[0] - 360 / 36.6) < 1e-9
    print("selftest PASS")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--mock", action="store_true")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--steps", type=int, default=4)
    ap.add_argument("--step-deg", type=float, default=360, help="motor degrees per step (+ = away from switch)")
    ap.add_argument("--pre-deg", type=float, default=90, help="motor degrees before the first reading")
    ap.add_argument("--rpm", type=int, default=20)
    ap.add_argument("--acc", type=int, default=2)
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    total = abs(a.pre_deg) + a.steps * abs(a.step_deg)
    if total > 1800:  # ~183 joint deg at 9.84; J5 travel is about 210 deg
        sys.exit(f"total {total:g} motor deg is more than 1800 (J5 travel); lower --steps/--step-deg")
    if not a.mock:
        print(f"J5 will move {total:g} motor deg (~{total / 9.837:.0f} joint deg) away from its switch.")
        if input("Arm supported, J5 off the switch with room ahead, hand on E-stop? type yes: ") != "yes":
            sys.exit("aborted")
    fake = MovingFake() if a.mock else None
    bus = Bus(fake) if a.mock else Bus.open(a.port, a.baud)
    try:
        run(bus, a.steps, a.step_deg, a.pre_deg, a.rpm, a.acc, fake.angle if a.mock else ask_angle)
    finally:
        bus.close()


if __name__ == "__main__":
    sys.exit(main())
