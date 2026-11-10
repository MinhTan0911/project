# Perception — surface-matching main path

## Scope
Own ar4_perception; read relevant SceneCandidates/GraspCandidates fields in interfaces.md
and transform conventions in frames.md. Delegate matcher implementation to ppf.md.
No segmentation, HSV classifier or PCA pose pipeline in the initial implementation.
Need actual camera frames, measured bin ROI and known CAD/scan models. Synthetic
fixtures can start earlier; do not claim physical accuracy from them.

## Data flow
InputValidator → Preprocessor → RoiFilter → SurfaceMatcher → PoseValidator → SuctionPlanner.
Run PPF + ICP directly on filtered ROI. Plane removal and pre-segmentation are disabled
optional optimizations. Keep original observed depth/cloud and full ROI for suction
support and collision occupancy; matched objects do not describe all obstacles.
Use a latest-frame-only worker, immutable configuration snapshot, bounded queues and
per-step timing. TF/action callbacks remain responsive while matching runs.

Input: finite XYZ, correct PointCloud2 fields/stride/endianness, source frame and
acquisition time. If reconstructing depth use matching intrinsics and explicit scale:
z=depth*scale, x=(u-cx)z/fx, y=(v-cy)z/fy. RGB registration is needed only if an optional
RGB path is enabled; absence of RGB does not block geometric surface matching.
Filtering: SOR then VoxelGrid. Hole fill off; if enabled later, mark synthetic samples
and never count them as observed evidence for suction sealing.
ROI: transform into bin coordinates for CropBox and return match input to source
optical coordinates. Preserve timestamp and original data mapping.
Matching: model loading/training, normals, PPF, ICP and validation follow ppf.md.
No match, ambiguity or deadline failure yields an empty executable-candidate list.
Suction: generate contact patches from accepted model pose and verify against observed
surface. Cup disk plus margin must avoid edges/holes, have adequate coverage and normal
consistency, and satisfy residual/compliance limits. CAD surface alone cannot prove
that a patch is visible or sealable. Full collision checking remains stage 8.

## Parameters
| Key | Initial value | Rule |
|---|---:|---|
| sor_mean_k | 20 | positive and below valid sample count |
| sor_stddev_mul | 1.0 | tune against legitimate edge removal |
| voxel_leaf_m | 0.003 | offline sweep 0.002–0.005 for 7–12 cm objects |
| hole_fill_enabled | false | synthetic samples excluded from seal evidence |
| roi_min/max_xyz_m | REQUIRED | measured bin-frame bounds |
| plane_removal_enabled | false | optional plan only after evidence |
| segmentation_enabled | false | optional plan only after evidence |
| max_input_age_s | 0.25 | static prototype; moving error budget overrides |
| suction_radius_m / edge_margin_m | REQUIRED | measured cup geometry/error budget |
| patch_residual_max_m | REQUIRED | sensor noise and allowable cup compliance |

## Implementation phases and gates
P1 Input + filters: empty/NaN/malformed/stale fixtures fail clearly; timestamps retained;
finite deterministic output within tolerance, bounded handling of sparse clouds.
P2 ROI: rotated-bin fixture excludes outside points; full ROI branch preserved;
no floor detector or segmentation dependency needed to run.
P3 Matching adapter: after PPF R1–R3, pass whole ROI to matcher; accepted model poses
become ObjectCandidates. Zero matches clears previous targets; unknown models do not
fall back to PCA. Full scene is still available to motion/collision consumers.
P4 Suction + replay: flat observed patch accepted; edge/hole/poor support rejected;
normal/pregrasp direction correct; deduplicated instances retain distinct IDs per snapshot.
Report pose errors and P50/P95 latency on held-out data. Optional optimizations are
separate later work only if their benefit is measured.

## Tests/build
Build/test ar4_perception and modified interface dependencies; one ROI→matcher→grasp
integration replay. Physical accuracy must meet cup-derived error budget; RViz and
synthetic fixtures alone do not prove it. Do not read segmentation.md for P1–P4.
