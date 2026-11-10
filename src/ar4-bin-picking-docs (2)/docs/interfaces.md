# Proposed interface contract v1 — surface matching

These are logical ROS interfaces to implement, not existing topic discovery results.
Camera endpoints are mapped to the current launch in [repo-map.md](repo-map.md); other endpoints remain proposed. Map driver topics at bringup. Freeze generated message/action definitions before
parallel producer/consumer changes. No package depends on another package's private headers.

## Standard ROS endpoints
| Endpoint | Type | Producer → consumer | Policy |
|---|---|---|---|
| /camera/depth/points | sensor_msgs/msg/PointCloud2 | camera → perception | consumer SensorDataQoS; publisher configured as default, inspect live; source frame/stamp |
| /camera/rgb/image_raw | sensor_msgs/msg/Image | camera → perception | synchronize for RGB-assisted path |
| /camera/depth/camera_info | sensor_msgs/msg/CameraInfo | camera → reconstruction | configured in current camera launch; live state not rechecked |
| /camera/rgb/camera_info | sensor_msgs/msg/CameraInfo | camera → projection | configured in current camera launch; live state not rechecked |
| /joint_states | sensor_msgs/msg/JointState | joint_state_broadcaster → MoveIt/TF | measured radians; unique joint names |
| /arm_controller/follow_joint_trajectory | control_msgs/action/FollowJointTrajectory | MoveIt → JTC | names match URDF; monitored action |
| /tf, /tf_static | tf2_msgs/msg/TFMessage | defined frame owners → all | standard dynamic/static QoS |
| /diagnostics | diagnostic_msgs/msg/DiagnosticArray | subsystems → monitoring | throttled faults and timing |

Cloud and RGB frames may differ. Use calibrated depth-to-color transform, intrinsics,
distortion/rectification and source pixel mapping. Never index an RGB image using
a downsampled cloud index. Depth-only operation remains available when RGB is absent,
but cannot claim color-based split validation. Confirm actual clock and sync behavior.

## Custom ROS schema to freeze in ar4_interfaces
Notation below is a design field list using ROS-compatible types. Each referenced
custom type is defined here; generate .msg/.action files only for the phase that uses them.

**PoseHypothesis.msg**
- string model_id; geometry_msgs/PoseWithCovariance pose
- float32 score; float32 visible_inlier_ratio; float32 residual_m
- bool orientation_ambiguous; bool covariance_valid
Score is a rank in [0,1] within one estimator, not a calibrated probability.
Covariance order x,y,z,rotX,rotY,rotZ; rotation uncertainty is local small-angle radians.
Unknown covariance: covariance_valid=false, never interpret zero array as certainty.

**ObjectCandidate.msg**
- uint32 candidate_id; sensor_msgs/PointCloud2 support
- geometry_msgs/Vector3 visible_extent_m; string match_status
- PoseHypothesis[] hypotheses
Candidate ID is unique only within snapshot. Support has the same stamp/frame as
snapshot; visible extent is not complete physical size under occlusion.
One candidate is one verified model instance, not one precomputed cluster. match_status
is VERIFIED or AMBIGUOUS; only VERIFIED can generate executable grasps. Support is
observed scene evidence associated after matching, not mandatory pre-segmentation.
Rejected hypotheses are diagnostics; they do not become ObjectCandidates.

**SceneCandidates.msg**
- std_msgs/Header header; uint64 snapshot_id; string calibration_id
- string status; ObjectCandidate[] objects
Header is optical frame and acquisition time. status is OK, EMPTY, INPUT_INVALID,
TF_UNAVAILABLE, MODEL_UNAVAILABLE or DEADLINE_MISSED. EMPTY includes no accepted matches. Error/empty publishes an empty
array that invalidates older unreserved candidates. No stale latching.

**GraspCandidate.msg**
- uint64 snapshot_id; uint32 candidate_id; string model_id
- geometry_msgs/PoseStamped tcp_contact; geometry_msgs/Vector3 outward_normal
- float32 patch_radius_m; float32 patch_residual_m; float32 score
Normal is in tcp_contact.header.frame_id, normalized, pointing away from surface.
TCP +Z points into surface; approach vector is -normal. Candidate is not executable
until motion validation succeeds. No parallel-jaw width field for suction.

**GraspCandidates.msg**
- std_msgs/Header header; uint64 snapshot_id; string calibration_id
- string status; GraspCandidate[] grasps
Status follows SceneCandidates. All stamps refer to original acquisition.

**TrackedObject.msg**
- uint64 track_id; uint64 source_snapshot_id; string model_id
- geometry_msgs/PoseWithCovariance pose; geometry_msgs/TwistWithCovariance twist
- bool covariance_valid; bool orientation_ambiguous; uint32 observation_count
Pose and twist are expressed in the enclosing array frame; twist linear velocity is
of the object origin. Orientation tracking is not implied by a position-only filter.

**TrackedObjects.msg**
- std_msgs/Header header; string calibration_id; TrackedObject[] tracks
Header is base_link and latest measurement time for this update. Predict all tracks
to this shared time; expire tracks separately using their last accepted observation.

**PickTarget.action**
- Goal: uint64 snapshot_id; uint64 track_id; bool moving;
  GraspCandidate grasp; builtin_interfaces/Time intercept_time; string calibration_id
- Result: bool success; string error_code; string detail
- Feedback: string state; float32 progress
For static picks track_id=0 and intercept_time=0; moving requires nonzero persistent
track_id and future intercept_time. Server reserves target, validates snapshot,
calibration, age and scene; action acceptance alone does not authorize motion.
Result codes: OK, STALE_TARGET, INVALID_TF, AMBIGUOUS, NO_PLAN, EXECUTION_FAILED,
COMM_FAULT, VACUUM_FAILED, CANCELLED, DEADLINE_MISSED. No automatic retry of a
possibly already executed goal; use action goal identity and task state.

**SetSuction.action**
- Goal: bool enable; builtin_interfaces/Duration timeout
- Result: bool success; bool seal_confirmed; string error_code
- Feedback: bool enabled; bool seal_confirmed; float32 pressure_pa; bool pressure_valid
Logical contract only: transport commands and pressure threshold await hardware spec.
Disable success means verified release according to configured sensor policy.
Missing seal sensor blocks closed-loop unattended pick acceptance.

## Internal outputs and QoS
/perception/objects: SceneCandidates; /perception/grasps: GraspCandidates;
/tracking/objects: TrackedObjects. Reliable volatile depth 1 for compact candidates;
large support payloads should become an optional debug output after profiling, through
an explicit schema migration. Debug clouds: sensor QoS, disabled by default.
/perception/scene_cloud: sensor_msgs/msg/PointCloud2, full unsegmented ROI before any
optional floor removal, source stamp/frame, SensorDataQoS. Motion occupancy uses this
branch plus measured bin/portal geometry, not only matched supports. Missing or stale
scene cloud blocks scene-dependent execution even if a model match exists.
No growing queues; a busy pipeline replaces pending frame with newest complete input.
Record drops. TF and action feedback run independently of PPF computation.

## Timing, validation and configuration
ROS time for sensor stamps/TF/intercept goals; monotonic time for local timeout/watchdog.
Do not mix epoch and Teensy boot clock without measured mapping and uncertainty.
All data carry calibration identity; calibration change flushes tracks and reservations.
Reject nonfinite values, nonunit quaternion, unknown frame, future measurement stamps
outside clock tolerance, expired data and incompatible schema at boundary.
Use deterministic candidate ordering. Parameter updates form an atomic validated snapshot;
geometry/calibration changes require inactive state. Tests: serialization round-trip,
empty invalidation, producer/consumer fixture, timestamp preservation and cancel path.

## Migration from the previous draft
Rename ObjectCandidate.segmentation_status to match_status; populate supports after
model matching. Remove PLANE_UNVERIFIED from mandatory pipeline errors and add
MODEL_UNAVAILABLE. Feed matcher from ROI directly; add full scene-cloud branch for
occupancy. If v0 was implemented elsewhere, update message definitions, all affected
producers/consumers and contract tests together. This bundle has no implemented nodes.
