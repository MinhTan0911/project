# ar4_custom_ik_plugin

Analytic AR4 IK for MoveIt 2 (ROS 2 Jazzy), copied 2026-11-10 from the old project
(`/home/tan/project/ros2_pj/src/ar4_custom_ik_plugin`, already ported to Jazzy there).
Solver class: `ar4_custom_ik_plugin/AR4KinematicsPlugin` (8 analytic branches, internal FK validation,
optional finite-difference DLS fallback, limits from the MoveIt model). Configured in
`annin_ar4_moveit_config/config/kinematics.yaml`. `joint_limit_lower`/`joint_limit_upper` (6 values each)
only narrow the model limits; used for the pick wrist configuration J4 in [-90, 90] deg (2026-11-30).

Model (standard DH fitted to the Annin URDF, base_link → ee_link, mm):
`FK(q) = Rx(pi) * PROD dh(d_i, q_i + off_i, a_i, alpha_i) * Tz(tool_z)`,
d = [-169.78, 0, 0, 222.94, 0, 0], a = [64.15, 305, 0, 0, 0, 0],
off = [90, -90, 180, 180, 0, -90]°, alpha = [90, 0, 90, 90, -90, 0]°, tool_z = 41 = `l6_length` (mk3).
mk3 and mk4/mk5 have identical joint origins in the Annin URDF.

Old-project conflicts fixed here (do not reintroduce):
- MATLAB MDH used J6 = 36.25 + 47.75 = 84 mm (mk1/2 flange + an old tool) → 43 mm off the URDF.
- The live old `kinematics.yaml` had d4 = 222.64 (MATLAB `l3`) → 0.30 mm off; its own comment said 222.94.
- The old roundtrip test only checked the `.hpp` defaults, so neither was caught.

Guard: `annin_ar4_moveit_config` test `test_urdf_consistency` compares this FK (geometry read from the
installed kinematics.yaml) with the URDF FK from `ar4_hardware/urdf/ar4_mks.urdf.xacro`
(≤ 0.01 mm / 0.01°), checks `tool_z_mm == l6_length`, and IK round-trips URDF poses.
Derivation scripts stay in the old project (`derivation/README.md` here is history only).
Standalone self-check: `test/test_ik_roundtrip.cpp` (header defaults; build command in CMakeLists.txt).
