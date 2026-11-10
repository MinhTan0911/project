# Sources and version checks

Checked 2026-09-28. These links support API orientation, not measurements for this robot.
The design decisions and suggested tuning values in this bundle are project proposals.

- [Jazzy ros2_control hardware components](https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/hardware_components_userdoc.html)
- [Jazzy writing a hardware component](https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/writing_new_hardware_component.html)
- [Jazzy joint trajectory controller](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)
- [OpenCV surface matching](https://docs.opencv.org/4.13.0/d9/d25/group__surface__matching.html)
- [MoveIt MoveGroupInterface tutorial — Rolling](https://moveit.picknik.ai/main/doc/examples/move_group_interface/move_group_interface_tutorial.html)

Jazzy control docs describe plugin lifecycle and controller interfaces. Match exact
on_init/export/read/write signatures to installed headers before implementation; do
not blindly port Humble/Iron hardware examples. JTC exposes a monitored trajectory
action; controller configuration and tolerances need explicit tests.

OpenCV reference describes PPF training/matching and ICP refinement. Online reference
is 4.13.0, not a claim that Ubuntu's installed OpenCV has this version. Confirm contrib
surface_matching module and actual signatures locally.

The MoveIt tutorial retrieved is Rolling; the attempted Jazzy tutorial URL was not
available during preparation. Treat the tutorial as conceptual guidance and check
installed Jazzy MoveIt headers/configuration for include paths, method signatures,
return codes and planning-scene behavior. Do not label a Rolling snippet Jazzy-tested.

No MKS/Teensy protocol or AR4 geometry source was supplied or verified. Obtain exact
hardware documentation before coding transport packets or enabling physical motion.
