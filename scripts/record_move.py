#!/usr/bin/env python3
"""Record /joint_states while you move the robot from MoveIt (RViz); save a graph of every move.

A move starts when a joint leaves its rest position by more than 0.05 deg and ends once every joint has
stayed within 0.02 deg for 1 s. Each move -> data/motion/<date>/<date_time>.csv + two graphs of every joint that moved (position and speed;
speed = the hardware's velocity from consecutive encoder samples, one per ~47 ms per joint):
  _0.5s.png  one mean point per GRAPH_S, to present;  _47ms.png  every sample, to look for faults and spikes.
The CSV keeps every sample, with the trajectory controller's reference (ref1..6). Its value at the end of the move is
the trajectory's last point (MoveIt's goal state), drawn as the goal line. Ctrl-C stops.

  python3 scripts/record_move.py
Needs the robot launch running. Only listens: sends nothing to the robot.
"""
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from sensor_msgs.msg import JointState

ROOT = Path(__file__).resolve().parent.parent
JOINTS = [f"joint_{i}" for i in range(1, 7)]
START_DEG, STILL_DEG, STILL_S, PRE_S = 0.05, 0.02, 1.0, 0.5
GRAPH_S = 0.5  # presentation graph: hides wobble faster than ~1 Hz, the _47ms graph shows it
POS_C, VEL_C = "#1f77b4", "#ff7f0e"  # left axis + position line, right axis + speed line (user's graph rules)
ROOM = 0.6  # extra axis range: position sits in the lower part, speed in the upper part, less overlap
PANEL_W, PANEL_H = 3.15, 2.4  # in: 2 columns = 16 cm, the text width of an A4 Word page; drawn at final size


def save(d, out, moved):
    """d: rows t, position x6, speed x6, controller reference x6 (s, deg, deg/s, deg)."""
    head = "t," + ",".join(f"{k}{i}" for k in ("pos", "vel", "ref") for i in range(1, 7))
    np.savetxt(f"{out}.csv", d, delimiter=",", header=head, comments="", fmt="%.6f")
    graphs(d, out, moved)


def graphs(d, out, moved):
    goal = np.full(6, np.nan)  # CSVs before 2026-12-15 17:41 have no reference
    if d.shape[1] >= 19:  # goal = reference unchanged for the last 0.3 s: a finished move holds it ~0.8 s,
        end = d[d[:, 0] >= d[-1, 0] - 0.3, 13:19]  # a move cut off by Ctrl-C changes it every controller cycle
        goal = np.where(np.ptp(end, axis=0) < 1e-6, d[-1, 13:19], np.nan)
    plot(d, moved, goal, f"{out}_47ms.png", "Every encoder sample (~47 ms per joint), for checking", 0.8)
    # windows centred on 0, GRAPH_S, 2 GRAPH_S ... s: the first point is at t = 0 (the pre-roll is at rest)
    k = np.round(d[:, 0] / GRAPH_S).astype(int)
    c = [i for i in np.unique(k) if i * GRAPH_S <= d[-1, 0]]
    m = np.array([d[k == i].mean(axis=0) for i in c])
    m[:, 0] = np.array(c) * GRAPH_S
    plot(m, moved, goal, f"{out}_0.5s.png", f"Each point = average of the {GRAPH_S} s centred on it, for presentation", 1.5)


def plot(d, moved, goal, path, note, lw):
    """One x-v-t graph per moved joint, 2 columns x 3 rows (J1 J2 / J3 J4 / J5 J6) for a portrait Word page:
    position solid on the left axis, speed dashed on the right axis, goal position (deg, NaN = unknown) dash-dot."""
    with plt.rc_context({"font.size": 8}):
        _plot(d, moved, goal, path, note, lw)


def _plot(d, moved, goal, path, note, lw):
    t = d[:, 0]
    n = len(moved)
    cols = 1 if n == 1 else 2
    rows = -(-n // cols)
    fig, ax = plt.subplots(rows, cols, figsize=(PANEL_W * 2, PANEL_H * rows + 0.6), squeeze=False)  # always 16 cm wide
    for a in ax.flat[n:]:
        a.set_visible(False)
    lg = []
    for c, j in enumerate(moved):
        top = ax.flat[c]
        twin = top.twinx()
        p, v = d[:, 1 + j], d[:, 7 + j]
        lp = top.plot(t, p, color=POS_C, ls="-", lw=lw, label="Position x")
        lv = twin.plot(t, v, color=VEL_C, ls="--", lw=lw, label="Velocity v")
        if np.isfinite(goal[j]):
            lg = [top.axhline(goal[j], color=POS_C, ls="-.", lw=0.9, alpha=0.8, zorder=1, label="Goal position x_goal")]
        for a, y, below, above in ((top, np.r_[p, goal[j]], 0.05, ROOM), (twin, np.r_[v, 0.0], ROOM, 0.05)):
            lo, hi = np.nanmin(y), np.nanmax(y)  # nan: no goal recorded
            span = (hi - lo) or 1.0
            a.set_ylim(lo - below * span, hi + above * span)
        if v.min() < -0.02 * np.abs(v).max():  # really negative (not rest noise): faint dotted line at v = 0
            twin.axhline(0, color=VEL_C, ls=":", lw=0.8, alpha=0.5)
        top.set_xlim(0, t[-1])
        # goal value in the title: inside the plot a curve crosses it on short moves
        top.set_title(f"J{j + 1}" + (f" (x_goal = {round(goal[j])}°)" if np.isfinite(goal[j]) else ""), fontsize=9)
        top.set_xlabel("Time t (s)")
        top.set_ylabel("Position x (deg)", color=POS_C)
        twin.set_ylabel("Velocity v (deg/s)", color=VEL_C)
        top.tick_params(axis="y", colors=POS_C)
        twin.tick_params(axis="y", colors=VEL_C)
        top.spines["left"].set_color(POS_C)
        twin.spines["right"].set_color(VEL_C)
        twin.spines["left"].set_visible(False)
        top.spines["right"].set_visible(False)
        top.grid(axis="y", alpha=0.3)  # horizontal grid of the position axis only
    fig.legend(handles=lp + lv + lg, loc="lower center", ncol=3, frameon=False)
    fig.suptitle(note, x=0.01, ha="left", fontsize=8.5)
    fig.tight_layout(rect=(0, 0.3 / fig.get_figheight(), 1, 1))  # bottom 0.3 in: legend; the note on top is already counted
    fig.savefig(path, dpi=300)
    plt.close(fig)


class Recorder:
    def __init__(self, out_dir):
        self.out_dir, self.rows, self.rest, self.moving = Path(out_dir), [], None, False
        self.ref = [np.nan] * 6  # latest controller reference (deg), nan until its first message
        self.out_dir.mkdir(parents=True, exist_ok=True)

    def set_ref(self, names, positions):
        """Trajectory controller reference (rad): at the end of a move, the trajectory's last point = the goal."""
        r = dict(zip(names, positions))
        self.ref = [np.degrees(r[j]) if j in r else np.nan for j in JOINTS]

    def add(self, t, pos, vel):
        self.rows.append([t, *pos, *vel, *self.ref])
        p = np.array(pos)
        if self.rest is None:
            self.rest = p
        if not self.moving:
            while self.rows[0][0] < t - PRE_S:  # idle: keep only the pre-roll
                self.rows.pop(0)
            if np.abs(p - self.rest).max() > START_DEG:
                self.moving = True
                print("moving ...", flush=True)
            return
        last = np.array([r[1:7] for r in self.rows if r[0] >= t - STILL_S])
        if np.ptp(last, axis=0).max() < STILL_DEG:
            self.finish()
            self.rest = p

    def finish(self):
        """Save the move recorded so far (also called on Ctrl-C)."""
        d, self.rows, self.moving = np.array(self.rows), [], False
        if len(d) < 2:
            return
        d[:, 0] -= d[0, 0]
        span = np.ptp(d[:, 1:7], axis=0)
        moved = [j for j in range(6) if span[j] > START_DEG]
        if not moved:
            return
        out = self.out_dir / time.strftime("%Y-%m-%d/%Y-%m-%d_%H%M%S")
        out.parent.mkdir(exist_ok=True)
        save(d, out, moved)
        print(f"saved {out}_0.5s.png + _47ms.png ({d[-1, 0]:.1f} s): " + ", ".join(
            f"J{j + 1} {d[-1, 1 + j] - d[0, 1 + j]:+.2f} deg, peak {np.abs(d[:, 7 + j]).max():.2f} deg/s"
            for j in moved), flush=True)


def main():
    rec = Recorder(ROOT / "data/motion")
    rclpy.init()
    node = rclpy.create_node("record_move")

    def on_state(m):
        i = [m.name.index(j) for j in JOINTS]
        v = m.velocity or [0.0] * len(m.name)
        rec.add(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                [np.degrees(m.position[k]) for k in i], [np.degrees(v[k]) for k in i])

    node.create_subscription(JointState, "/joint_states", on_state, 100)
    node.create_subscription(JointTrajectoryControllerState, "/joint_trajectory_controller/controller_state",
                             lambda m: rec.set_ref(m.joint_names, m.reference.positions), 10)
    print("recording /joint_states: move the robot from MoveIt, Ctrl-C to stop", flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        if rec.moving:
            rec.finish()


if __name__ == "__main__":
    main()
