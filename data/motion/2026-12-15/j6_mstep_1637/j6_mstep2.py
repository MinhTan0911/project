#!/usr/bin/env python3
"""J6 MStep 128 trial, part 2 (user's OK 2026-12-15: "được, thử j6 trước đi"). Part 1 (real_1629.json) ended at the switch,
nothing written.   j6_mstep2.py PORT OUT.json
From the switch, never more than 2 motor turns (51 deg) away from it until the last move back to where J6 stood before.
Same slow move at MStep 16 and 128 the way the robot code streams it, the speed unit, homing, then J6 is put back (MStep 16,
HmSpeed 60). Never silent while moving: after 250 ms without a byte the Teensy stops all six drivers."""
import fcntl, json, re, sys, termios, time
import numpy as np
sys.path[:0] = ["/home/tan/f_project/scripts", "/tmp/claude-1000/s/459622464335/scratchpad/j6"]
from mks_rs485 import AXES, Bus, MksError, be, speed_bytes
A, C, DEG = 6, 16384, 16384 * 14 / 360
BACK = 114731 - 44441  # switch -> where J6 stood before part 1, counts
FOUND = dict(mode=4, ma=800, hold=4, mstep=16, mplyer=1, respond=1, active=0, hmtrig=1, hmdir=1, hmspeed=60, endlimit=0, hmmode=0)
SRC = open("/home/tan/f_project/src/ar4_hardware/include/ar4_hardware/mks_bus.hpp").read()
K = {k: float(re.search(rf"\b{k} = ([\d.]+)", SRC)[1]) for k in ("lead_s", "correct_s", "cruise_s", "hold_s")}


class Stop(Exception):
    pass


class J6:
    def __init__(self, bus, say):
        self.bus, self.say, self.t0, self.rows, self.sent, self.phys = bus, say, time.monotonic(), [], [], 0

    def ask(self, code, n=1):
        for _ in range(6):
            try:
                return self.bus.request(A, code, reply_len=n, timeout=0.03)
            except MksError as e:
                err = e
        raise Stop(f"J6 does not answer {code:02X} ({err}): E-stop pressed or cable?")

    def switch(self):
        return self.ask(0x34)[0] & 1

    def axis(self, tag="", io=None):
        a = time.monotonic(); p = int.from_bytes(self.ask(0x31, 6), "big", signed=True); R = self.rows
        if R:  # a jump to 0 from standstill is the driver zeroing its counter, not motion
            zeroed = len(R) > 1 and abs(R[-1][1] - R[-2][1]) <= 4 and abs(p) <= 64 and abs(p - R[-1][1]) > 60
            self.phys += 0 if zeroed else p - R[-1][1]
        R.append(((a + time.monotonic()) / 2 - self.t0, p, tag, io, self.phys))
        return R[-1][:2]

    def halt(self):
        for _ in range(5):
            try:
                if self.bus.request(A, 0xF5, bytes(7), timeout=0.05)[0] == 1:
                    return True
            except MksError:
                pass
        return False

    def f5(self, speed, acc, goal, tag):
        for _ in range(3):  # absolute target: safe to repeat
            try:
                if self.bus.request(A, 0xF5, speed_bytes(speed, acc) + be(goal, 4, signed=True), timeout=0.05)[0] == 1:
                    return
                raise Stop(f"{tag}: F5 refused")
            except MksError as e:
                err = e
        raise Stop(f"{tag}: no reply to F5 ({err})")

    def rpm(self, r, sec=0.08):
        k = next((i for i in range(len(r) - 1, -1, -1) if r[-1][0] - r[i][0] >= sec), None)
        return 0.0 if k is None else (r[-1][1] - r[k][1]) / C / (r[-1][0] - r[k][0]) * 60

    def watch(self, sec, allow, what):
        p0, end = self.axis("still")[1], time.monotonic() + sec
        while time.monotonic() < end:
            p = self.axis("still")[1]
            if abs(p - p0) > allow:
                raise Stop(f"J6 moved {(p - p0) * 360 / C:.1f} motor deg by itself: {what}")

    def go(self, goal, speed, acc, top, tag, io=False):
        """one F5 to an absolute axis value; top = highest motor rpm that may be seen"""
        goal = round(goal); r, t0 = [self.axis(tag)], time.monotonic()
        start, limit = r[0][1], 3 + abs(goal - r[0][1]) / C * 60 / (speed / 8) * 1.3
        self.f5(speed, acc, goal, tag); still, moved = None, time.monotonic()
        while True:
            r.append(self.axis(tag, self.switch() if io else None))
            v, d = self.rpm(r), (r[-1][1] - start) * np.sign(goal - start)
            if abs(v) > top * 1.35 + 2:
                raise Stop(f"{tag}: {v:.0f} rpm, expected at most {top}")
            if d < -300 or d > abs(goal - start) + 300:
                raise Stop(f"{tag}: left its path ({d:.0f} counts of {abs(goal - start)})")
            moved = time.monotonic() if abs(v) > 0.3 or abs(r[-1][1] - goal) <= 60 else moved
            if time.monotonic() - t0 > limit or time.monotonic() - moved > 1.5:
                raise Stop(f"{tag}: stands still or too slow, {goal - r[-1][1]} counts left")
            if abs(r[-1][1] - goal) <= 60 and abs(v) < 0.3:
                still = still or time.monotonic()
                if time.monotonic() - still > 0.2:
                    return np.array([x[:2] for x in r])
            else:
                still = None

    def stream(self, goal, dps, units, acc, tag):
        """constant joint speed the way MksBus::command() drives it: a new F5 (speed, target) about every 47 ms"""
        start = self.axis(tag)[1]; s = np.sign(goal - start); v0, ac = dps * DEG, 10 * DEG; tr = v0 / ac; T = abs(goal - start) / v0 + tr

        def plan(t):
            if t >= T: return goal, 0.0, 0.0
            if t < tr: return start + s * .5 * ac * t * t, s * ac * t, s * ac
            if t > T - tr: return goal - s * .5 * ac * (T - t) ** 2, s * ac * (T - t), -s * ac
            return start + s * v0 * (t - tr / 2), s * v0, 0.0
        t0, sent = time.monotonic(), 0
        while True:
            t = time.monotonic() - t0; cmd, v, a = plan(t); ts, enc = self.rows[-1][:2]; age = time.monotonic() - self.t0 - ts
            lead, close = v * K["lead_s"], K["correct_s"] if v == 0 else K["cruise_s"]
            if a * v < 0:
                lead = np.sign(v) * min(abs(lead), v * v / (2 * abs(a))); close = min(max(abs(v / a), K["correct_s"]), K["cruise_s"])
            target = round(cmd + lead); enc += (v - a * age / 2) * age
            want = max((v + a * K["hold_s"] + (cmd - enc) / close) * (1 if target >= enc else -1), 0) * 60 / C * units
            sent = sent if sent >= 1 and abs(want - sent) < .65 else min(max(round(want), 1), 100 * units)
            self.f5(sent, acc, target, tag); self.sent.append((t0 + t - self.t0, sent, tag))
            while time.monotonic() - t0 < t + .047:
                p = self.axis(tag)[1]
                if abs(p - plan(time.monotonic() - t0)[0]) > 2 * DEG:
                    raise Stop(f"{tag}: J6 is {abs(p - plan(time.monotonic() - t0)[0]) / DEG:.1f} deg away from the plan")
            if t > T + .3 and abs(p - goal) <= 60:
                break
            if t > T + 3:
                raise Stop(f"{tag}: {goal - p} counts left at the end")
        r = np.array([x[:2] for x in self.rows if x[2] == tag]); n = np.array([x[1] for x in self.sent if x[2] == tag])
        return slow(r, n[8:-12] / units)

    def home(self, top, tag, sec=None, limit=40):
        """0x91. sec: only watch the speed that long, then stop. Rows: t, axis, IN_1, driver status, travel."""
        if self.switch():
            raise Stop(f"{tag}: the switch input is still closed {self.phys / DEG:.0f} deg away from the switch (wire?)")
        if self.bus.request(A, 0x91, timeout=0.1)[0] != 1:
            raise Stop(f"{tag}: go home refused")
        r, t0, done, hit, moving, p0 = [], time.monotonic(), None, None, time.monotonic(), self.phys
        while True:
            x = self.axis(tag); io = self.switch(); run = self.ask(0xF1)[0]; r.append((*x, io, run, self.phys))
            hit = self.phys if hit is None and io else hit; v = self.rpm(r)
            if self.phys > p0 + C / 8:
                raise Stop(f"{tag}: J6 goes the wrong way")
            if self.phys < (-C if hit is None else hit - C / 2):
                raise Stop(f"{tag}: J6 ran past the switch")
            if hit is None and abs(v) > top * 1.35 + 2:
                raise Stop(f"{tag}: {v:.0f} rpm, expected at most {top}")
            if sec and time.monotonic() - t0 > sec:
                if not self.halt():
                    raise Stop(f"{tag}: the stop was not confirmed")
                self.watch(0.3, C, "stop"); self.watch(0.5, 60, "after the stop of a homing")
                return np.array(r)
            moving = time.monotonic() if abs(v) > 0.5 else moving
            if not sec and run == 1 and abs(x[1]) <= 64 and hit is not None:
                done = done or time.monotonic()
                if time.monotonic() - done > 0.5:
                    return np.array(r)
            else:
                done = None
                if time.monotonic() - moving > (1.0 if hit is None else 5.0):  # on the switch the zero comes ~2 s later
                    raise Stop(f"{tag}: stands still, switch {'reached' if hit is not None else 'not reached'}, status {run}, axis {x[1]}")
            if time.monotonic() - t0 > limit:
                raise Stop(f"{tag}: homing not finished after {limit} s")

    def write(self, want, what, **kv):
        """write settings, J6 must not move, and nothing else may change"""
        keys = [k for k in kv if k != "hmspeed"] + (["hmtrig", "hmdir", "hmspeed", "endlimit"] if "hmspeed" in kv else [])
        for cmd, ok in self.bus.write_params(A, {k: {**want, **kv}[k] for k in keys}):
            if not ok:
                raise Stop(f"{what}: driver refused {cmd:02X}")
        self.watch(1.0, 200, what)
        new = self.bus.read_config(A)
        if new != {**want, **kv}:
            raise Stop(f"{what}: read back { {k: (want[k], new[k]) for k in new if new[k] != want[k]} }")
        self.say(f"  written: {what}; read back OK; J6 did not move")
        return new


def slow(r, rpm_sent):
    """ripple of a slow constant-speed move in joint deg/s: per 47 ms, per 0.5 s; largest distance from a straight line"""
    d = (r[:, 1] - r[0, 1]) / (r[-1, 1] - r[0, 1]); m = (d > .06) & (d < .94); t, p = r[m, 0], r[m, 1] / DEG
    v = lambda h: np.diff(np.interp(np.arange(t[0], t[-1], h), t, p)) / h
    e = p - np.polyval(np.polyfit(t, p, 1), t); k, n = np.unique(rpm_sent, return_counts=True)
    return dict(dps=float(np.polyfit(t, p, 1)[0]), ripple_47ms=float(v(.047).std()), ripple_500ms=float(v(.5).std()), off_line_deg=float(np.abs(e).max()), rpm_sent={float(a): int(b) for a, b in zip(k, n)})


def steady(r):
    """rpm in the middle of a fast move, its ripple over 47 ms, time lost in the ramps"""
    t, p = r[:, 0], r[:, 1]; d = (p - p[0]) / (p[-1] - p[0]); m = (d > .15) & (d < .85); k = np.polyfit(t[m], p[m], 1)[0]
    v = np.diff(np.interp(np.arange(t[m][0], t[m][-1], .047), t, p)) / .047 / C * 60; on, off = t[np.argmax(d > .004)], t[np.argmax(d > .996)]
    return dict(rpm=float(k / C * 60), ripple_rpm=float(v.std()), ramps_s=float(off - on - .992 * abs(p[-1] - p[0]) / abs(k)))


def homed(r, say, tag):
    t, io, run, ph = r[:, 0], r[:, 2], r[:, 3], r[:, 4]; i = int(np.argmax(io > 0)); k = max(0, i - 25); end = ph[i:].min()
    o = dict(rpm=float(np.polyfit(t[k:i], ph[k:i], 1)[0] / C * 60), contact_deg=float(ph[i] / DEG), past_motor_deg=float((ph[i - 1] - end) * 360 / C),
             stop_s=float(t[i + int(np.argmax(ph[i:] <= end + 8))] - t[i]), finished_s=float(t[i + int(np.argmax(run[i:] == 1))] - t[i]))
    say(f"  {tag}: {abs(o['rpm']):.1f} rpm, contact {o['contact_deg']:+.2f} deg from the first one, ran {o['past_motor_deg']:.1f} motor deg past it, still after {o['stop_s'] * 1e3:.0f} ms, finished after {o['finished_s']:.1f} s")
    return o


def trial(j, say):
    before, out = {}, {}
    for joint, _, addr in AXES:
        before[joint] = j.bus.read_config(addr); s = j.bus.read_status(addr)
        if s["run"] != 1 or s["rpm"] or s["protected"]:
            raise Stop(f"nothing written: {joint} is not at rest (run {s['run']}, {s['rpm']} rpm, protected {s['protected']})")
    cfg = before["J6"]; bad = {k: (cfg[k], v) for k, v in FOUND.items() if cfg[k] != v}

    def at_zero(allow):
        z = j.bus.read_status(A); say(f"  at the switch: axis {z['encoder']}, pulse counter {z['pulses']}, switch {'closed' if j.switch() else 'open'}")
        return abs(z["encoder"]) <= 64 and abs(z["pulses"]) <= allow
    if bad or not at_zero(16) or not j.switch():
        raise Stop(f"nothing written: J6 is not as part 1 left it, settings {bad}")
    j.axis("start")
    say("MStep 16: one slow motor turn (26 deg at 2.38 deg/s), then go home")
    out["16 slow"] = j.stream(C, 2.38, 1, 150, "16 slow")
    out["16 home"] = homed(j.home(60, "16 home"), say, "homing at MStep 16, HmSpeed 60")
    if not at_zero(16):
        raise Stop("nothing written: the counters are not 0 at the switch")
    c128 = j.write(cfg, "MStep 128", mstep=128)
    r = out["128 scale"] = steady(j.go(C / 4, 40, 243, 40, "128 scale")); unit = abs(r["rpm"]) / 40
    say(f"  speed 40 ran {abs(r['rpm']):.2f} rpm: one unit = {unit:.4f} rpm (manual: 0.125)")
    if abs(unit - .125) < .0125:
        j.go(0, 280, 243, 35, "128 back")
        out["128 slow"] = j.stream(C, 2.38, 8, 243, "128 slow")
        out["128 35rpm"] = steady(j.go(2 * C, 280, 243, 35, "128 35rpm"))
        h = j.home(60, "128 home 60", sec=1.2); t, p = h[:, 0] - h[0, 0], h[:, 4]; m = t > .6
        hv = out["128 home 60 rpm"] = float(abs(np.polyfit(t[m], p[m], 1)[0]) / C * 60)
        say(f"  go home with HmSpeed 60 ran {hv:.1f} rpm: one unit = {hv / 60:.4f} rpm")
        if abs(hv / 60 - .125) < .02:
            c128 = j.write(c128, "HmSpeed 480", hmspeed=480)
        else:
            say("  HmSpeed does not follow MStep: left at 60")
        out["128 home"] = homed(j.home(60, "128 home"), say, f"homing at MStep 128, HmSpeed {c128['hmspeed']}")
    else:
        say("  NOT the manual's unit: no faster move, back to the switch"); j.go(0, 40, 243, 40, "128 back")
    if not at_zero(128):
        raise Stop("counters not 0 at the switch: settings left as they are")
    if c128["hmspeed"] != 60:
        c128 = j.write(c128, "HmSpeed back to 60", hmspeed=60)
    j.write(c128, "MStep back to 16", mstep=16)
    r0 = len(j.rows); j.go(j.rows[-1][1] + BACK - j.phys, 35, 150, 35, "back to start", io=True)
    w = [(x[4] / DEG, x[3]) for x in j.rows[r0:] if x[3] is not None]; ch = [f"{b[0]:.2f} deg -> {b[1]}" for a, b in zip(w, w[1:]) if a[1] != b[1]]
    say(f"  switch input on the way back: {w[0][1]} at {w[0][0]:.2f} deg, changes {ch}"); out["switch changes"] = ch
    after = {joint: j.bus.read_config(addr) for joint, _, addr in AXES}
    say(f"J6 is {(j.phys - BACK) / DEG:+.2f} deg from where it stood before the trial; settings of all six drivers {'as found' if after == before else 'DIFFER'}")
    return out


def session(ser, path, say=lambda s: print(time.strftime("%H:%M:%S"), s, flush=True)):
    j, out, why = J6(Bus(ser), say), {}, "finished"
    try:
        out = trial(j, say)
    except BaseException as e:
        why = f"STOPPED: {e or type(e).__name__}"; say(why); say("  J6 stop " + ("confirmed" if j.halt() else "NOT CONFIRMED"))
    finally:
        try:
            end = time.monotonic() + 2.4  # the Teensy trips when the port closes < 2 s after a motion frame
            while time.monotonic() < end:
                j.axis("closing")
        except Stop:
            pass
        json.dump({"result": why, "out": out, "rows": j.rows, "sent": j.sent}, open(path, "w"))
    return why, out


if __name__ == "__main__":
    import serial
    from j6_close import users
    port, path = sys.argv[1:3]
    print(time.strftime("%H:%M:%S"), "J6 starts to turn in 20 s", flush=True); time.sleep(20)
    if users(port):
        raise SystemExit(f"nothing done, the port or the robot is in use: {users(port)}")
    ser = serial.Serial(port, 115200, timeout=0.002, exclusive=True); fcntl.ioctl(ser.fd, termios.TIOCEXCL)
    try:
        time.sleep(0.3); why, out = session(ser, path)
    finally:
        ser.close()
    for k, v in out.items():
        print(f"{k:16s}", {a: round(b, 4) if isinstance(b, float) else b for a, b in v.items()} if isinstance(v, dict) else v)
