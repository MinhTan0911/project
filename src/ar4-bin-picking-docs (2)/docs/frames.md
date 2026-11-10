# Frames and calibration

Camera naming is mapped in [repo-map.md](repo-map.md). The diagram below is logical ownership, not a verified live TF topology; camera body intermediates are omitted. Robot/world/bin/tool frames remain proposed.

## Proposed TF ownership
```text
world
├── base_link → robot joints → tool0 → suction_tcp
├── bin_frame
└── camera_link → camera_depth_optical_frame
               → camera_color_optical_frame
world → object_target_<id>    (dynamic visualization only)
```
Actual camera frame names and intermediate frames come from the driver. Camera driver
owns optical transforms; robot_state_publisher owns arm URDF; calibrated static
publisher owns world→camera_link and world→bin_frame. World→base_link must have one
owner only. A fixed base joint in URDF and a separate static publisher cannot both own it.
Object TFs are for visualization; stamped messages with expiry authorize execution.

Body convention: X forward, Y left, Z up. Optical convention: X right, Y down, Z forward.
Do not equate camera_link and depth optical frame. World may coincide with base only
if explicitly defined and recorded; nominal camera height is not an extrinsic calibration.
Bin origin proposed at interior floor center, +Z up, X along one measured bin edge.
15 mm base thickness is not a substitute for measured floor pose.

## Transform algebra
Notation ^A T_B maps coordinates from B into A: p_A = ^A T_B p_B.
^base T_object = ^base T_world · ^world T_camera_link ·
^camera_link T_optical · ^optical T_object.
For a TCP candidate substitute object with tcp. tf2 lookup target=base_link,
source=message.header.frame_id, time=acquisition time. Stage 8 uses this transform;
stage 9 returns the result once. Validate rotation determinant +1, orthogonality,
finite translation and normalized quaternion. Never assume transform direction from a filename.

Suction convention: TCP origin is cup contact center at calibrated contact condition;
TCP +Z points from cup toward contacted surface. With outward surface normal n,
z_tcp=-n, pregrasp point p_pre=p_contact+d*n (d>0). Choose x tangent by projecting a
preferred base axis into the tangent plane; use another axis if nearly parallel;
y=z×x; normalize and recompute x=y×z. Symmetric surfaces allow yaw optimization for IK.
If MoveIt targets tool0, use ^base T_tool0 = ^base T_tcp · inverse(^tool0 T_tcp).
Calibrate cup compression and tool offset; do not hide it in arbitrary grasp offsets.

## Eye-to-hand procedure
1. Verify URDF scale, joint zero/sign and TCP/flange definitions. Choose board type,
   measured dimensions, camera intrinsics and mount; collect these before solver code.
2. Rigid board on tool; fixed camera. At diverse stationary robot poses record
   A_i=^base T_tool and B_i=^optical T_board at synchronized acquisition times.
3. Unknown X=^base T_optical and Y=^tool T_board satisfy A_i Y = X B_i.
   If Y is measured, estimate X from A_i Y inverse(B_i). If both unknown, solve the
   coupled problem with rotational/translational excitation; pure translation is degenerate.
4. For relative hand-eye solver: inverse(A_j) A_i Y = Y inverse(B_j) B_i.
   Solve Y, recover X_i, refine jointly with outlier rejection. Map solver API inputs
   explicitly to these equations; never pass eye-in-hand arrays unchanged by analogy.
5. Hold out poses and check board reprojection plus metric position/orientation residuals.
   Coverage must span reachable bin region. Repeatability alone is not absolute accuracy.
6. Compute ^world T_camera_link = ^world T_base · X · inverse(^camera_link T_optical).
   Save frame IDs, transform direction, units, calibration ID/date, intrinsics ID,
   board geometry, residuals and held-out results. Publish with a Python launch file
   invoking tf2_ros static_transform_publisher using named arguments.

## Parameters and acceptance
Required measured values: world/base definition, extrinsic, bin pose, tool offset,
board dimensions. Suggested offline test tf_timeout_s=0.05 and max_target_age_s=0.25
are starting values only; moving_pick derives its stricter age budget from speed/error.
Static extrinsics do not expire because their stamp is old; validate calibration identity
and availability. Dynamic robot states/transforms do need time coverage.

F1: transform utilities tested with known 90° rotation + translation, inverse roundtrip,
optical/body conversion, TCP offset and nonidentity world/base.
F2: calibration dataset and solve; reject degeneracy, outliers and reversed transforms.
F3: held-out measurements meet allocated grasp error budget (see moving plan); missing
TF and extrapolation produce no motion. Publish object visualization TF only while valid;
consumers must not mistake buffered old TF for a current target.
Scope: ar4_calibration, calibration YAML and targeted bringup. No perception redesign.
