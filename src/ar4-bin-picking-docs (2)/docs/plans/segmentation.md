# Optional preprocessing — plane removal / segmentation

## Status and scope
OFF by default. This file is a contingency plan, not a prerequisite for perception
or surface matching. Do not implement it during the main P1–P4 or PPF R1–R5 phases.
PPF + ICP operates directly on the filtered ROI and supplies model identity/pose.

## When to add an optimization
Use held-out captures to establish a concrete issue: background dominates matching
runtime, false floor matches persist, or crowded ROI causes excessive hypothesis cost.
Try one optimization at a time and compare accuracy, false accepts and P95 latency
against the whole-ROI baseline. Touching objects alone do not mandate clustering.

## Optional floor removal
Use measured floor geometry or normal/height-constrained RANSAC. Never remove the
largest plane blindly: it may be an object's face. If floor cannot be verified, retain
whole ROI and run the baseline matcher. Lack of detected floor alone is not a match
failure. Keep floor/wall collision geometry independent of this optimization.

## Optional segmentation
Euclidean/DBSCAN or registered RGB-D masks produce search regions only. A region may
contain several objects; match multiple hypotheses inside it. One region is not proof
of one instance. Preserve whole-ROI fallback when region generation is inconclusive.
No standalone HSV classification or PCA pose is required.
PPF still validates model support, symmetry and duplicate poses. Identical coplanar
surfaces can remain unobservable; do not convert uncertainty into a confirmed instance.

## Parameters and phases
plane_removal_enabled=false; segmentation_enabled=false in baseline configuration.
If enabled experimentally, tune floor-distance/normal/height gates from calibration
and depth noise; tune cluster tolerance against voxel spacing and object scale.
No optional threshold becomes mandatory for launching the default pipeline.

O1 Reproduce one measured baseline limitation and record dataset/config/metrics.
O2 Implement only the selected optimization in ar4_perception, retaining original ROI.
O3 A/B replay: no new false-positive executable targets, no loss of required-instance
recall at declared tolerance, and measurable latency or accuracy gain. Otherwise leave
it disabled. Check floor occlusion, touching objects, object-top planes and sparse data.

Build only affected perception code and its matcher seam. No firmware/motion redesign.
