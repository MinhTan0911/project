# AR4 IK derivation (mk3 origin 2026-06-12, re-derived for mk4 2026-06-18)

Scripts that derived + verified the analytic IK now in the C++ solver.
Run with `PYTHONNOUSERSITE=1 python3 <script>` (system scipy needs numpy 1.x).

## What was wrong (original mk3 fork)
The old internal MDH table did NOT describe the AR4 URDF: the twist between
consecutive joint axes was shifted (MDH had joint1∥joint2 (0°), URDF/real arm has
joint1⊥joint2 (90°)). So no frame+sign+offset wrapper could fix it — `/compute_ik`
returned -31 for every pose. The fix was to derive a canonical standard-DH table
straight from the URDF FK; the SAME method was re-run for the official **mk4** URDF.

## The scripts (run in this order to reproduce)
- `struct_check.py` — frame-independent proof of the mismatch (common-normal distance +
  twist angle between consecutive joint axes; MDH vs URDF).
- `calib_mdh.py` — shows even a full 24-param frame+sign+offset calibration sticks at
  ≥212 mm / 64° (confirms not reconcilable).
- `fit_dh.py` — derives the CORRECTED canonical standard-DH table from the URDF FK
  (constrained LM fit; base A=Rx(180), tool=Tz(41)). Reproduces URDF FK to ~0. Writes
  `dh_clean.npy` (clean table) / `dh_fit.npy`.
- `analytic_ik_clean.py` — the analytic IK on the corrected table; roundtrips 300/300
  vs URDF FK. This is the algorithm ported to C++.

## Corrected canonical DH (mk4 — matches the solver's `SolverGeometry` now)
d = [-169.78, 0, 0, 222.94, 0, 0] mm ; a = [64.15, 305, 0,0,0,0] mm
off = [+90,-90,+180,+180,0,-90]° ; alpha = [+90,0,+90,+90,-90,0]° ; base=Rx(180); tool=Tz(41mm)

> mk3 fork had d3=-7, d4=222.63, a1=64.2, off6=+90. Official **mk4** URDF: d3=0 (no 7 mm
> lateral offset), d4=222.94, a1=64.15, and joint_6 origin rpy 0 → off6 flips to **-90**.

## Where it lives in C++
`src/ar4_custom_ik_solver.cpp`: `forwardKinematicsT07Meters` + `solveAnalyticBranch`
(structural DH constants baked in; `SolverGeometry` in the .hpp holds the no-param fallback
defaults — `kinematics.yaml` normally overrides them).
Verify: `ros2 run ar4_custom_ik_plugin ik_roundtrip_urdf`
→ **2000/2000 solved, FK cross-check max 3.7e-6 m, exit 0** (re-run 2026-06-18, mk4).

## RESUME status (updated 2026-06-18)
1. ✅ **Live `/compute_ik` through MoveIt — DONE** (the "Gazebo sim" wording was misleading;
   no Gazebo needed). Tested headless via `move_group`: mk3 2026-06-13 (minimal move_group,
   /compute_ik on FK(q=0) → q≈0, full /compute_fk roundtrip ~1e-6 m); mk4 2026-06-18 via
   `demo.launch.py ar_model:=mk4` + `ik_roundtrip_check.py` (4 configs, pos_err ≤ 1.8e-6 m,
   analytic-only). Offline `ik_roundtrip_urdf` re-run today: 2000/2000.
   ⏳ Only remaining: end-to-end **trajectory execution in Gazebo** (needs GPU/display — the
   sim runs but is janky on software render; not a kinematics gap).
2. ✅ **DONE — no unused MATLAB constants/comments remain.** The MATLAB codegen residue
   (emxArray/rt_/codegen) was already removed; `mdh()` is the live, hand-written DH transform.
   What's left is one *intentional* history comment in the .hpp explaining why the MDH model
   was abandoned — kept on purpose, not leftover clutter.
3. ⚪ **Optional, not done — Cartesian straight-line path.** `ar4_cartesian_path.{hpp,cpp}`
   is implemented and exercised by the `cartesian_demo` test, but is NOT wired into any pick
   node (e.g. `ar4_astra_bin_picking/motion/task_node.py`). Wire it only if a straight-line
   approach/retreat segment is wanted for the pick; otherwise leave as a standalone capability.
