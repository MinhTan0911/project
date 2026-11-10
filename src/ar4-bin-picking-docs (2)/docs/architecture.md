# Architecture baseline

## Repository reconciliation (2026-09-28)
See [repo-map.md](repo-map.md) for implemented packages and the next bounded phase.
User decision (2026-10-02): the PPF + ICP recognition path below supersedes the
former mandatory RANSAC/clustering/HSV/PCA sequence. See decisions.md.
MK4, suction and exact MKS variant are not verified implementation facts.
Recognition still requires model data and validation; tool-dependent work still
requires actual tool confirmation and measurements.

## Scope and facts
ROS 2 Jazzy / Ubuntu 24.04. AR4-MK4-style custom 6-DOF arm; exact URDF and transmissions
must describe the built robot, not an assumed stock AR4. Suction end effector.
Astra Pro RGB-D, fixed overhead nominal 1 m, 640×480; robot and 2020 portal are
mechanically isolated. Bin on 15 mm wood plate; dimensions and top elevation unknown.
Objects normally 0.07–0.12 m. Below 0.05 m, point sparsity and adjacent coplanar
faces require separate tuning/validation. No promise of full 6D observability from one view.

Joint inventory: J1 Nema17 base; J2 Nema23 shoulder; J3 Nema17 elbow; J4 Nema11 roll;
J5 lead-screw Nema17 wrist pitch; J6 Nema14 wrist roll. J5 motor-to-joint mapping
may be nonlinear and must come from measured linkage geometry.

## Ownership and proposed packages
| Package | Owns | Does not own |
|---|---|---|
| ar4_interfaces | Versioned messages/actions | Algorithm or wire protocol |
| ar4_perception | Input/filter/ROI, matching orchestration, suction proposals | Robot execution |
| ar4_pose_estimation | Model store, PPF/ICP, pose validation stages 5–6 | Unknown-object recognition |
| ar4_calibration | Extrinsic files, TF validation, calibration utilities | Duplicate camera optical TF |
| ar4_motion + ar4_moveit_config | Scene, stage 8, stage 9 handoff, MoveIt trajectories | Driver protocol |
| ar4_hardware | ros2_control SystemInterface, Teensy transport | IK in ROS Mode A |
| ar4_task | FSM, target reservation, suction sequence | Raw actuator control |
| ar4_tracking | Identity, prediction, interception proposal | Unchecked live trajectories |
| ar4_bringup | Python launch/config assembly | Algorithm logic |

Use existing equivalent packages if present. These boundaries do not require one
process per stage. Start with pure C++ stage functions and bounded worker callbacks;
use components only if profiling justifies shared memory/composition.

## Confirmed perception path (2026-10-02)
```text
Input → filtering → ROI → PPF matching + ICP → pose validation / deduplication
      → suction candidate → collision/TF validation → execution
```
Known CAD/scan model is required. Match directly against the ROI, without mandatory
instance clusters. The matched model ID gives identification and its rigid transform
gives pose. Multiple object instances require separate verified hypotheses. Unknown
or unmatched objects are not executable targets; no automatic PCA fallback.

## Mapping to original stage numbers
| Legacy stage | Revised implementation |
|---|---|
| 0 Input | stamped camera cloud; RGB optional for the main geometric path |
| 1 Pre-processing | SOR + VoxelGrid; hole filling disabled by default |
| 2 ROI | measured bin CropBox, preserve source data for grasp/collision checks |
| 3 Plane removal | optional optimization, disabled by default |
| 4 Segmentation | optional search-region proposal, disabled by default |
| 5 Identification | model ID from accepted surface match |
| 6 Pose | PPF hypotheses + ICP refinement + validation/deduplication |
| 7 Grasp | observed suction patch and normal, ranked candidates |
| 8 Collision/accessibility | IK and approach sweep against full scene |
| 9 Camera→robot | publish validated base-frame grasp without double transform |
| 10 Execution | approach→seal→lift→drop→release |

Stages 3–6 do not need separate nodes or algorithms. Stages 5–6 run in one matching
module; optional stages 3–4 are added only after benchmark evidence. The user
confirmed this replacement of the mandatory floor→cluster→features→PCA baseline
on 2026-10-02. This approval does not establish implementation or physical accuracy.
Stage 8 internally transforms poses into the planning frame; stage 9 exposes that
validated result. Stage 2 may transform points into bin coordinates then return them
to source optical coordinates. Preserve acquisition timestamps throughout.
Keep an unsegmented ROI branch for occupancy and observed suction support. Unmatched
objects remain collision obstacles. Filtering the matcher input must not erase walls,
floor or neighbors from the planning scene; measured bin geometry remains required.

## Execution/control boundary
Proposed Mode A: MoveIt → FollowJointTrajectory → joint_trajectory_controller →
SystemInterface joint setpoints → host/Teensy serial link → Teensy local bounded
interpolation/RS485 → MKS closed-loop drivers. MKS owns inner position/current loops.
Teensy FK can be diagnostic; Teensy IK is dormant in this mode. Only one controller
may command the arm. JTC trajectory interpolation and Teensy smoothing must not
independently retime the path or accumulate delay.

Mode B: standalone Teensy Cartesian IK requires its own reviewed collision/limit
strategy and is outside ROS integrated picking baseline. Confirm A/B before writing
live trajectory/control code. Buffered full-trajectory offload is a different
controller design, not something silently added to SystemInterface.write().

## Task lifecycle and fault policy
Idle → Scan → ComputePose → PlanPath → Pick → Place → Idle. Add Fault and Cancelled
states, bounded retries and explicit recovery. Snapshot scene and target once per
static attempt; revalidate before execution. Vacuum acknowledgment differs from
verified seal. No lift without seal feedback; no automatic release on a fault while
carrying an object. Fault actions for gravity-loaded axes require tested hold/brake
behavior. Moving mode adds tracking/reservation/deadline checks to this sequence.

## Integration phases and acceptance
A0: map actual repo and record open decisions; no guessed device values.
A1: interface + timestamp/frame fixtures; all producers agree on units.
A2: offline ROI→PPF/ICP→validation→suction; optional floor/segmentation excluded; negative cases publish no executable candidates.
A3: calibrated scene + mock Mode A; all obstacles and TCP offsets verified.
A4: transport fault tests + static hardware validation; see hardware gate.
A5: tracking replay + timed mock execution; moving gate in moving_pick.md.
Each phase uses package-scoped checks in testing.md. Static acceptance does not
qualify dynamic interception. Do not add moving complexity to basic filtering tasks.
