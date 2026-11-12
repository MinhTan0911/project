#!/usr/bin/env python3
"""Six simulated MKS SERVO*D drivers on a pseudo-terminal, for testing backend:=mks without hardware.

  python3 scripts/mks_sim.py            # prints the pty path, e.g. /dev/pts/7
  ros2 launch annin_ar4_moveit_config demo.launch.py backend:=mks port:=/dev/pts/7

Answers 0x34 (IO), 0x47 (config: SR_vFOC, Respond on, Active off, HmTrig High, limit-switch homing, EndLimit off),
0x31 (encoder), 0x91 (go home: runs towards a switch ~2 motor turns away, axis = 0 there),
F5 (absolute axis, real-time update, acc ramp; speed 0 = stop). Synthetic behaviour, not a driver model.
"""
import os
import sys
import time
import tty

from mks_rs485 import checksum

APPROACH = [-1, -1, 1, -1, -1, -1]  # axis direction towards each switch, as measured on the robot 2026-11-11 (J6 unknown)
HM_RPM = 120
CPR = 0x4000


def main():
    master, slave = os.openpty()
    tty.setraw(slave)
    print(os.ttyname(slave), flush=True)
    os.set_blocking(master, False)
    pos = [12345.0 * (i + 1) for i in range(6)]
    tgt, rpm, acc, vel = list(pos), [0.0] * 6, [0] * 6, [0.0] * 6
    switch = [p + a * 2 * CPR for p, a in zip(pos, APPROACH)]
    homing = [False] * 6
    cfg = bytearray(34)
    cfg[0], cfg[13], cfg[14], cfg[17], cfg[21], cfg[26] = 5, 1, 0, 1, 0, 0
    buf, last = b"", time.monotonic()
    while True:
        try:
            buf += os.read(master, 256)
        except BlockingIOError:
            pass
        except OSError:
            time.sleep(0.01)  # no client attached yet
        while len(buf) >= 4:
            i = buf.find(b"\xFA")
            if i < 0:
                buf = b""
                break
            buf = buf[i:]
            code = buf[2]
            n = {0xF5: 11}.get(code, 4)
            if len(buf) < n:
                break
            f, buf = buf[:n], buf[n:]
            addr = f[1]
            if checksum(f[:-1]) != f[-1] or not 1 <= addr <= 6:
                continue
            a = addr - 1
            if code == 0x47:
                data = bytes(cfg)
            elif code == 0x31:
                data = int(round(pos[a])).to_bytes(6, "big", signed=True)
            elif code == 0x34:  # IO: IN_1 high = on the switch (NC wiring)
                data = bytes([int(switch[a] != 0.0 and (pos[a] - switch[a]) * APPROACH[a] >= 0)])
            elif code == 0xF1:  # motor status: 5 homing, 1 stopped
                data = bytes([5 if homing[a] else 1])
            elif code == 0x91:
                homing[a], data = True, b"\x01"
            elif code == 0xF5:
                speed = int.from_bytes(f[3:5], "big")
                axis = int.from_bytes(f[6:10], "big", signed=True)
                homing[a] = False
                if speed == 0:
                    tgt[a], vel[a] = pos[a], 0.0
                else:
                    tgt[a], rpm[a], acc[a] = float(axis), float(speed), f[5]
                data = b"\x01"
            else:
                continue
            r = bytes([0xFB, addr, code]) + data
            time.sleep(0.0008)  # turnaround + reply time at 115200
            os.write(master, r + bytes([checksum(r)]))
        now = time.monotonic()
        dt, last = now - last, now
        for k in range(6):
            if homing[k]:
                nxt = pos[k] + APPROACH[k] * HM_RPM / 60 * CPR * dt
                if (nxt - switch[k]) * (pos[k] - switch[k]) <= 0:
                    pos[k] = tgt[k] = 0.0
                    switch[k] = 0.0
                    homing[k] = False
                else:
                    pos[k] = nxt
                continue
            # F5 ramp: +1 rpm per (256-acc)*50 us (acc 0: instant), braking to stop at the target
            e = tgt[k] - pos[k]
            vmax = rpm[k] / 60 * CPR
            if acc[k]:
                a_max = CPR / 60 / ((256 - acc[k]) * 50e-6)
                want = min(vmax, (2 * a_max * abs(e)) ** 0.5) * (1 if e > 0 else -1)
                vel[k] += max(-a_max * dt, min(a_max * dt, want - vel[k]))
            else:
                vel[k] = vmax * (1 if e > 0 else -1)
            step = vel[k] * dt
            if abs(e) <= abs(step) or abs(e) < 1:
                pos[k], vel[k] = tgt[k], 0.0
            else:
                pos[k] += step
        time.sleep(0.0005)


if __name__ == "__main__":
    sys.exit(main())
