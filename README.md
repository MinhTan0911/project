# Astra Pro camera workspace — ROS 2 Jazzy

Pipeline stage **0 (Input)** for the fixed, eye-to-hand Astra Pro.
Source: https://github.com/orbbec/ros2_astra_camera
Upstream revision: `f7e71d9ce806e788cb48d8580aac2c778fba4214`.
This is the original Astra Pro OpenNI2/UVC driver configuration, not Astra Pro Plus.

## First use

Run once in your own terminal (sudo will request your password):

```bash
cd /home/tan/f_project
./scripts/install_camera_usb_rules.sh
```

Connect/reconnect the camera, then start it:

```bash
./scripts/start_camera.sh
```

The script sources Jazzy and this workspace automatically. Ctrl+C stops the camera.
The native Python launch file can also be run after sourcing the workspace:

```bash
ros2 launch astra_camera astra_pro_jazzy.launch.py
```

## Configuration and topics

RGB and depth: 640×480 at 30 FPS. XYZ point cloud enabled; IR image stream and
colored point cloud disabled. Depth registration remains off until RGB/depth
alignment has been checked on real hardware. No world-to-camera transform is
invented: eye-to-hand calibration is a separate step.

Expected topics after the camera opens:

- `/camera/rgb/image_raw` and `/camera/rgb/camera_info`
- `/camera/depth/image_raw` and `/camera/depth/camera_info`
- `/camera/depth/points`

RGB is remapped from the upstream `color` topic namespace. Images and camera info
must be consumed together; use the returned optical frame IDs and camera intrinsics.
The launch defaults to RGB USB ID `2bc5:0501`; inspect `lsusb` if RGB does not open.
For a verified different product ID, pass its decimal value as `uvc_product_id:=...`.

## Verify on hardware

In another terminal, use the setup matching your shell:

```bash
# Bash
source /opt/ros/jazzy/setup.bash
source /home/tan/f_project/install/setup.bash
# For zsh use setup.zsh instead of setup.bash for both commands.
ros2 run astra_camera list_devices_node
ros2 topic list
ros2 topic hz /camera/rgb/image_raw
ros2 topic hz /camera/depth/points
```

Stop each `topic hz` command with Ctrl+C before running the next.
In RViz2, use the point cloud header frame as Fixed Frame and add PointCloud2
(`/camera/depth/points`) and Image (`/camera/rgb/image_raw`). If nothing appears,
check publisher QoS using `ros2 topic info -v` and match RViz reliability.

## Rebuild

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon build --symlink-install --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF'
```

Local Jazzy adaptations: `cv_bridge` and `image_geometry` `.hpp` includes,
`OnSetParametersCallbackHandle::OnSetParametersCallbackType`, explicit `<cstdint>`,
and respecting CMake build type instead of forcing Debug. Other-model and legacy XML launch examples have been removed; use the Python launch above on Jazzy.
Single-process compilation avoids a GCC internal crash observed during setup.

The main dependencies were already installed on this machine. USB rules are installed, and live RGB, depth, point clouds, and camera info have been verified.

## Setup verification result

Both packages built successfully on Ubuntu 24.04 / ROS 2 Jazzy. The installed
Python launch passed argument validation. After installing USB rules and reconnecting,
USB detected RGB `2bc5:0501` and depth `2bc5:0403`. OpenNI detected one Astra.
Live subscriptions received all five expected topics:

- RGB: 640×480, `rgb8`, `camera_color_optical_frame`.
- Depth: 640×480, `16UC1` (driver configured in millimeters), `camera_depth_optical_frame`.
- XYZ cloud: 640×480, fields x/y/z, `camera_depth_optical_frame`.
- RGB and depth camera info: 640×480 with nonzero focal lengths.

This confirms streaming, not geometric calibration or RGB/depth alignment accuracy.
The upstream driver emits a duplicate plugin-factory warning and USB thread priority
warning; neither prevented the observed streams.

## Project design documents

The design bundle is located at [src/ar4-bin-picking-docs (2)](src/ar4-bin-picking-docs%20%282%29/README.md), not at workspace-root `docs/`.
Start with the [repository map and first phase](src/ar4-bin-picking-docs%20%282%29/docs/repo-map.md) and [decision register](src/ar4-bin-picking-docs%20%282%29/docs/decisions.md).
The setup verification above is a prior recorded result; the 2026-09-28 documentation audit did not rerun hardware streaming.

## AR4 PC-planned MKS bridge

The new [ar4_hardware package](src/ar4_hardware/README.md) provides the Jazzy
position-control plugin, dynamic mock, USB bridge protocol and fault tests.
[Teensy firmware build instructions](firmware/README.md) cover Arduino IDE Verify
and compile-only scripts. Real MKS communication remains disabled until the exact
firmware protocol and mechanical conversion are verified; no firmware was flashed.
