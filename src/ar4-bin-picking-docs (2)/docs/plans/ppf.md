# Surface matching — main recognition and pose module (stages 5–6)

## Scope and decision
Own ar4_pose_estimation; interface adapter in perception only when requested. Proposed
single backend: OpenCV contrib surface_matching (PPF3DDetector + ICP). Verify installed
OpenCV provides this module; Python wheel names do not establish C++ link availability.
Do not implement a second PCL PPF backend in the same phase. Known CAD/scan models are
required; unknown/unmatched objects produce no pick target. No separate PCA pose or
HSV classification path. Input is the whole filtered ROI; plane removal and instance
segmentation are not prerequisites. Missing model data blocks real matching, not
synthetic tests or input/filter development.

## Model and pose contract
ModelStore holds model_id, units, model-frame origin, surface samples/normals, physical
bounds, symmetry group and allowed suction regions. Scale model once to meters; cache
key includes model hash, units, sampling parameters, normals policy and library version.
Mesh normals use consistent outward orientation; scene normals need explicit viewpoint
policy tested against model training. Reject NaN, degenerate normals and empty samples.
PPF cloud matrix is Nx6 float: xyz + normal xyz. Matching returns hypotheses mapping
model coordinates to scene coordinates, ^optical T_model; prove direction with a
known transformed fixture before integrating. Preserve model origin rather than
replacing it with partial-cloud centroid.

## Pipeline and validation
Train once per immutable model/config. Scene preparation → estimate normals → match
→ top-K pose clustering → bounded ICP refinement → independent pose validation.
Use finite search budgets; background worker avoids blocking ROS/TF. Vote count is
not probability. Verify residual, visible support, plausible dimensions, floor/wall
penetration, overlap with observed scene and allowed suction patch. Visibility-aware
verification must not punish every occluded model point as an outlier. Conversely,
a tiny planar match cannot validate the full object pose.
Symmetric shapes: compare rotations modulo model symmetry; report unobservable yaw
instead of arbitrary flips. Multiple instances require spatially distinct support
and duplicate suppression. Build observed support by associating scene points with
the transformed model using distance/normal gates; this support is not a guaranteed
complete instance mask. Reject inseparable explanations; compare poses modulo model
symmetry and do not suppress distinct nearby instances merely because boxes overlap.
Publish one ObjectCandidate per verified instance with model_id, pose and support.
Retain unmatched scene points as occupancy; they are not necessarily free space.

## Parameter contract
Model sampling distance relative to diameter initial 0.03; feature distance bin
relative 0.05; angular bins initial 30; scene sampling fraction initial 0.1. Confirm
parameter meaning against installed OpenCV constructor/match signature before use.
These dimensionless quantities are not meters. Model point density cannot create
information missing from 640×480 depth. Normal radius initial 0.01 m; top_k=5;
ICP iteration budget=30. Residual/inlier thresholds are REQUIRED from depth noise,
model accuracy and suction tolerance; do not call library defaults a quality gate.
max_match_time_ms: set from measured end-to-end budget; expiration emits failure.

## Implementation phases
R1 Model loader + cache + transform-direction tests; reject unknown units and wrong
scale, check symmetric metadata and version invalidation. No ROS required.
R2 One-model synthetic match with known 6D transform; report translation and symmetry-aware
rotation error. Build/link surface_matching explicitly; fail clearly if unavailable.
R3 ICP and verifier: reject wrong model, low-support plane, bad normal field and scale
mismatch; refinement may not overwrite a better verified candidate with a worse result.
R4 Whole-ROI recorded scenes with partial views and multiple instances: publish PoseHypothesis contracts,
calibrated score semantics and ambiguity; integrate one perception adapter.
R5 Benchmark held-out captures: recall at declared position/rotation tolerance, false
accepts, P50/P95 runtime and cache startup. Error budget must satisfy suction footprint;
no real-robot accuracy claim from synthetic ICP residual alone.

## Build/tests
Use ar4_pose_estimation package tests plus one message/adapter test when integrated.
Model fixtures stay small; large CAD/bags use manifests with hashes, never prompt dumps.
See sources.md for upstream API; latest online OpenCV is not assumed installed version.
