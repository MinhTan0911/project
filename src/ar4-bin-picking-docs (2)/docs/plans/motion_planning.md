# Motion planning — stages 8–10

## Scope / prerequisite decision
Own ar4_motion and ar4_moveit_config; use existing robot description unchanged unless
geometry correction is explicitly in scope. Proposed Mode A from architecture must be
confirmed before trajectory implementation; do not silently choose standalone Teensy IK.
Need actual URDF/SRDF, joint limits, joint names, tool0→suction_tcp, bin/portal geometry,
calibrated TF and controller mapping. Mock planning can use clearly marked fixtures.

## Design
SceneManager installs floor/base plate, bin walls, camera body and 2020 portal solids,
plus neighboring object geometry/occupancy with conservative uncertainty padding.
Use full /perception/scene_cloud and measured static geometry; unmatched objects stay
obstacles. Matching supports alone are not a complete collision map.
Planning scene is in base_link or another explicitly configured planning frame; transform
all objects and grasps consistently. Wait for scene update acknowledgment/readback.
SceneValidator rejects stale scene/target, missing joints, invalid calibration and
unresolved object support. Scene revision is a task-side ID recorded with each plan;
any relevant scene change invalidates plan before dispatch.

GraspPlanner transforms source TCP once, checks IK and full robot/tool approach sweep.
Prefer TRAC-IK or bio_ik if limits/singularities make baseline IK unreliable; verify
Jazzy availability/build compatibility and test plugin loading before selecting it.
No assumed binary package availability. Multiple IK seeds must respect measured bounds.

MotionExecutor sequences pregrasp→contact→vacuum seal→lift→drop→release→retreat.
For each MoveGroupInterface plan/execute call check moveit::core::MoveItErrorCode.
A Cartesian path fraction must meet the declared complete-path tolerance; partial
paths never execute as successful approach. Validate jumps, collisions, limits and
time parameterization. FollowJointTrajectory result/tolerances are also monitored.
Attach the picked object's collision geometry after confirmed acquisition; detach
only after release at drop. Allow intended cup/target contact only for relevant links
and segment; keep wall/neighbor collisions active. Never disable all collisions.

## Parameters
planning_group, joint_names, controller/action namespace, planning_frame, TCP link:
REQUIRED from actual configuration. Initial mock planning_time_s=2.0,
velocity_scale=0.1, acceleration_scale=0.1; these are not validated hardware limits.
pregrasp_distance_m, lift_distance_m, collision_padding_m, goal tolerances and contact
allowance: derive from bin geometry, tool compliance and calibrated errors. Planning
budget for moving pick is separate and may reject this slow static configuration.

## Phases and acceptance
M1 Configuration/scene in RViz+mock: every measured obstacle represented, correct TCP,
all six joints mapped; missing geometry/calibration prevents live enable.
M2 Static feasibility: reachable free target succeeds; target in wall, unreachable
pose, missing TF, stale joints and target age failure all reject before execution.
M3 Mock pick cycle: each stage checks result; failure/cancel halts progression; seal
failure prevents lift; attached object participates in lift/drop collision checking.
M4 Hardware static qualification after hardware gate: measured pose error, bounded
tracking error, seal/release feedback and recovery evidence across the bin.
M5 Dynamic handoff only after moving_pick acceptance; ordinary MoveGroup planning is
not assumed to guarantee arrival time at a moving target.

## Tests/build
Package-scoped build; integration launch test with mock controller, actual description
and scene fixtures. Inject planning timeout, partial Cartesian path, controller abort,
scene revision change and cancellation. A visually correct RViz animation is not
proof of collision coverage, joint limits or trajectory timing.
