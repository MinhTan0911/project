# AR4 bin picking — design contract

Root [AGENTS.md](../../AGENTS.md) rules (memory, boundaries, control split, models) apply and win over this baseline. This bundle is a **design baseline**, not proof that packages/APIs/calibration exist — check [docs/repo-map.md](docs/repo-map.md) and [docs/decisions.md](docs/decisions.md).

## Stack
Ubuntu 24.04, ROS 2 Jazzy, AR4-MK4-style 6-DOF, suction TCP, fixed Orbbec Astra Pro (~1 m), Teensy 4.1 → RS485 → MKS ServoD. PCL, OpenCV, Eigen, tf2. C++17 production, Python offline.

## Working
- Read this file + **one** relevant plan (routing below); only the needed sections of interfaces/frames.
- Before editing: state phase, allowed paths, acceptance checks. Implement one phase fully, stop at its gate. No TODO stubs, fake test success, silent fallbacks, unrelated refactors/renames/upgrades.
- Changing a shared contract (units, frames, messages, stage order) = scoped migration updating producers, consumers and tests.
- Missing physical data blocks only hardware work; keep doing mock/offline work.
- Verify Jazzy signatures in installed headers; don't copy Humble/Rolling APIs.
- Build/test only affected packages + one integration seam ([docs/testing.md](docs/testing.md)).
- Report: changed paths, checks + outcomes, blockers; failure excerpts only. Planning tasks produce decisions/phases/gates, not code; raise contradictions instead of redesigning.

## Routing
| Task | Read | Source |
|---|---|---|
| Frame/ROI/filter/detection/suction | docs/plans/perception.md | src/ar4_perception/ |
| Segmentation (only after measured need) | docs/plans/segmentation.md | src/ar4_perception/ |
| PPF / 6D pose | docs/plans/ppf.md | src/ar4_pose_estimation/ |
| TF/calibration | docs/frames.md | src/ar4_calibration/ |
| Scene/IK/trajectory | docs/plans/motion_planning.md | src/ar4_motion/, src/ar4_moveit_config/ |
| Serial/plugin/FSM | docs/plans/hardware_interface.md | src/ar4_hardware/, src/ar4_task/, approved firmware/ files |
| Tracking/interception | docs/plans/moving_pick.md | src/ar4_tracking/ |
| Messages | docs/interfaces.md | src/ar4_interfaces/ + named consumers |

## Contracts
- Pose: PPF + ICP on the filtered ROI (decision 2026-10-02). No mandatory plane removal, clustering, HSV or PCA pose; plane removal/segmentation stay off until evidence justifies them. Unmatched objects → no pick target. Keep full ROI for collision.
- SI units (m, rad, s), quaternion x,y,z,w. Acquisition timestamps on detections. No identity TF fallback. No stale targets on empty/error frames.
- Feedback = measured driver state, never commanded positions. No step/dir backend.
- Never invent MKS addresses, packets, checksums, baud rates, gearing, limits, calibration, vacuum thresholds or stop/brake behavior.
- Handle explicitly: empty/NaN clouds, ambiguous poses, missing/stale TF, MoveIt errors, serial timeout/NACK/checksum, cancellation, vacuum failure.
- Live motion needs calibrated geometry, verified limits and tested fault handling; mock until then.
- Suction, MK4 and ServoD specifics are assumptions pending confirmation.
