# Moving-object picking — staged extension

## Scope and unresolved physical meaning
Own ar4_tracking plus narrowly scoped task/motion adapters. Static picking must pass first.
Moving may mean conveyor, moving tray/bin, or independently moving loose objects; user
has not specified which. Do not assume conveyor speed, encoder or straight-line motion.
Baseline for offline prototype: rigid object in approximately constant translational
motion over a short horizon. Rotation, collisions and pile rearrangement invalidate it.
A moving bin also requires time-varying wall/obstacle geometry and swept collision checks.

## Tracking design
Transform each measurement into base_link at acquisition time before association.
Associate by gated position covariance, model ID and shape; ambiguous association
holds/rejects track rather than swapping IDs. State x=[px,py,pz,vx,vy,vz]^T,
F(dt)=[[I,dt*I],[0,I]], H=[I,0]. For piecewise constant random acceleration with
variance sigma_a² use Q=sigma_a²*[[dt^4/4*I,dt^3/2*I],[dt^3/2*I,dt^2*I]].
Use actual dt, calibrated measurement covariance R, Joseph covariance update and
Mahalanobis gating. Reject nonpositive time steps; reset on clock/calibration change.
Position-only tracking does not estimate full angular velocity; rapidly rotating
objects require an explicit orientation/dynamics extension before moving grasp.
Track TTL, confirmation observation count and gating threshold are dataset parameters.

## Interception/timing
Given measurement time t_m, predict p(t_hit)=p_m+v*(t_hit-t_m). Keep acquisition,
processing completion, planning dispatch, controller start, cup contact and seal times
separate. Transform measurements at t_m; prediction handles future object position.
Plan iteratively: propose t_hit → predict target → solve feasible trajectory duration
and scheduling delay → update t_hit. Reject when no convergence/feasible window within
bounded iterations. Never execute a static plan toward old measured position.

Arrival/contact alone is insufficient: suction requires dwell to form a seal. Proposed
final approach must match target velocity and track contact through seal confirmation;
validate relative slip against cup tolerance. If available controller cannot do this,
limit scope to a stopped-object workflow or a separately qualified speed range—do not
claim moving picking complete. Standard MoveGroup calls do not promise timed interception.

## Error and latency budget
Let r_patch be minimum observed usable patch radius, r_cup cup radius, m edge margin.
Available planar capture error e_allow = r_patch-r_cup-m, which must be positive.
Require conservative sum e_calibration+e_pose+e_robot+e_prediction+|v|*delta_t < e_allow,
using a consistent confidence level; uncertainty and bias must not be counted as zero.
A 3-sigma position envelope comes from propagated covariance; add bounded acceleration
model error and clock/actuation jitter. Derive max_target_age and max_prediction_horizon
from this inequality. Vertical/normal-angle and seal dwell tolerances need separate gates.
No fabricated millisecond budget before speed, cup geometry and measured latency exist.

## Execution ownership and collision
Task coordinator reserves one track; revalidates identity, freshness, uncertainty,
calibration and scene before dispatch. Freeze or revise target only up to a declared
commit deadline. After commit, changes trigger the tested abort/hold policy, not an
unbounded replanning loop. Use one arm command authority; do not run Servo and JTC
simultaneously. Any Servo/timed-controller extension requires a new scoped integration plan.
Check time-indexed/swept obstacles over approach, contact, lift and retreat. Static scene
snapshot alone is insufficient for moving neighbors or bin walls. Drop region must
also be checked. Cancellation and seal loss remain first-class states.

## Parameters and prerequisites
motion_mode (REQUIRED physical description), measured speed/acceleration bounds,
clock_offset_uncertainty_s, actuator_delay/jitter, seal_dwell_s, cup/patch radius,
measurement_covariance and process_noise. Prototype confirmation_count=3,
max_association_miss_count=2, max_intercept_iterations=5 are starting choices only;
TTL and horizon must come from capture-error budget. Encoder input is optional only
if it exists and its timestamp/scale/calibration are supplied.

## Phases / acceptance
D0 Capture synchronized recordings and timing traces; identify physical motion and
clock domains. Budget fields complete, no hardware execution.
D1 Offline tracker: known-speed synthetic/replay tests bound prediction error; test
occlusion, track crossing, duplicate/out-of-order stamps, lost target and clock reset.
D2 Interception simulation: timing jitter and acceleration sweeps meet capture budget;
infeasible/uncertain tracks reject; report miss distance at true contact time.
D3 Controller-in-loop mock: scheduled contact + velocity matching + seal dwell, dynamic
obstacles, cancellation and deadline miss. Reject stale goals before motion.
D4 Restricted real trials only after static/hardware gates and measured budget pass;
record success, misses, aborts, seal failures and P95/P99 timing against speed range.
D5 Expand envelope only with new recorded evidence. Requalification is required when
cup, model dynamics, control rate, camera timing or geometry changes.

## Build/test scope
Test ar4_tracking first; then task/motion seam only. Do not rebuild PPF for a Kalman bug.
Replay uses ROS simulation time consistently, watchdog tests use monotonic time.
Acceptance requires velocity-compatible contact during seal, not just accurate prediction.
