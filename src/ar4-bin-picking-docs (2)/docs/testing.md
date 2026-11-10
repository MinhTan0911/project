# Package-scoped build and validation

## Commands for the eventual ROS workspace
This bundle alone has no ROS packages: do not run these here and claim build success.
From the mapped workspace root, replace ar4_perception with the affected package.
```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to ar4_perception --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
colcon test --packages-select ar4_perception --event-handlers console_direct+
colcon test-result --test-result-base build/ar4_perception --verbose
```
If dependencies already build and have not changed, --packages-select can shorten the
build. If ar4_interfaces changed, rebuild affected consumers and run their contract
checks; testing only interfaces cannot establish compatibility. In zsh use setup.zsh.
Run rosdep against the named affected package paths only when dependency setup is
needed; no blanket upgrades. For pure documentation changes, links/schema consistency
checks are sufficient; no ROS test is implied.

## Test layers
1. Pure C++ unit tests (ament_cmake_gtest): filters, transforms, symmetry handling,
   parser, tracker math and failure cases. Seed randomness and set numeric tolerances.
2. ROS integration (launch_testing): topic stamps/QoS, empty invalidation, TF missing,
   action cancellation and plugin lifecycle; minimal nodes for the changed seam.
3. Recorded replay: fixed bag hash, config hash, software versions, use_sim_time=true
   on all replay consumers; fixed calibration. Split tuning/held-out sessions.
4. Mock control: measured-state simulation, controller failures and watchdog tests.
5. Bench/real robot: separate measured record; never mark complete from simulated pass.

## Minimum fixture matrix
| Area | Positive | Negative |
|---|---|---|
| Input/filter | finite organized cloud | empty, NaN, malformed fields, stale stamp |
| ROI | rotated calibrated bin | wrong bounds/frame, empty ROI |
| Optional floor filter (only if enabled) | verified floor | dominant object top, floor occlusion |
| Surface matches | known models directly in ROI, multiple instances | wrong model, duplicate poses, ambiguous coplanar faces |
| Pose/grasp | known transform, flat disk | wrong scale, symmetric yaw, edge/hole |
| TF | nonidentity chain + TCP | missing, wrong direction, extrapolation |
| Motion | free reachable target | wall collision, stale scene, partial path |
| Hardware | fresh feedback/valid packet | unplug, NACK, checksum, reboot, duplicate |
| Moving | bounded linear motion | acceleration, crossing IDs, jitter, missed deadline |

## Metric record and gate
Save a short report with commit/version, fixture/config/calibration IDs, CPU, point
counts, P50/P95 latency, error distributions and negative-case rejects. For moving use
P99 timing too. Accuracy limits derive from cup/patch error budget; specify them before
tuning. Mark NOT RUN and reason for unavailable hardware/data, never PASS by assumption.
Only broaden tests when interface changes, new failures or unresolved risk justify it.

## Short handoff template
Task/phase; changed files; verified commands/results; current contract decisions;
remaining blocker; next single phase. No full terminal dump or repeated architecture.
