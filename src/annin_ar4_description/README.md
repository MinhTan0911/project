# annin_ar4_description

Copied 2026-11-10 from Annin-Robotics/ar4_ros_driver `main` (ROS 2 Jazzy), MIT license (see LICENSE).
Local changes, arm only (this robot: **mk3**, MKS drivers):

- Kept `config/mk3.yaml` only; `mesh_dir: ar4_mk5` because upstream `meshes/ar4_mk3` lacks the split
  meshes the macro needs (kinematics identical). Added `Link_5_Col.STL`/`Link_6_Col.STL` (missing upstream,
  taken from the old project).
- `joint_6` origin now reads `l6_length` (upstream hardcoded 0.041). `l6_length` = J5 axis → J6 flange
  (`ee_link`) = 41 mm for mk3, **not yet measured on the real arm**. The old MATLAB MDH used
  36.25 + 47.75 = 84 mm (mk1/2 flange + an old tool) — that is the 43 mm "J6 conflict"; do not reuse it.
- Removed gripper, Gazebo and upstream ros2_control xacros (old Teensy STEP/DIR driver).
  ros2_control for MKS: `ar4_hardware/urdf/ar4_mks.urdf.xacro`.
