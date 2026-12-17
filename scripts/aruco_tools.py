#!/usr/bin/env python3
"""Single ArUco markers (DICT_4X4_50, same dictionary as the ChArUco board, which owns IDs 0-16).

  sheet   one A4 page: flange marker 40 (100 mm), bin corners 20-22 and test objects 30-33 (50 mm),
          each with corner cut marks (8 mm white border around the black edge, keep it)

  bin-roi one frame (--image or --topic) with bin markers 20, 21, 22 -> sift roi_px [x, y, w, h]
          21 sits on the corner between 20 and 22; the 4th corner = 20 + 22 - 21 (3D, marker centres).
          --config FILE rewrites its roi_px line. Pixels are on the undistorted grid with the same K (what
          pipeline_node crops; the legacy sift_detector_node uses raw frames).
          Markers on the bin floor corners: --inset-mm -28 (out to the walls) --rim-mm 129 (rim above them).
  objects ROS node: markers 30-33 -> TF <camera frame> -> aruco_<id> and PoseArray /aruco_objects
          (with base_link -> camera from handeye, RViz/tf2_echo give the poses in base_link)
  selftest synthetic check of bin-roi

Marker size = black outer edge. Print at 100 % / actual size and measure one marker.
The printed copy in use (2026-11-25) came out at 92 %: 40 = 92 mm, 20-22 / 30-33 = 46 mm (the --marker-mm defaults).
Marker frame (all commands): centre of the marker, x right, y up, z out of the paper.
"""
import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

import re

from charuco_calib import (A4_MM, ARUCO, DICT, DPI, T_to_pose7, load_intrinsics, marker_corners, marker_pose,
                           render_marker, rot)

MARKERS = [  # (id, mm, use)
    (40, 100.0, "flange"),
    (20, 50.0, "bin"), (21, 50.0, "bin corner"), (22, 50.0, "bin"),
    (30, 50.0, "object"), (31, 50.0, "object"), (32, 50.0, "object"), (33, 50.0, "object"),
]
# Cut border >= 8 mm: with 2-4 mm the paper edge is a near-duplicate square and detectMarkers drops the marker
QUIET_MM, LABEL_MM, GAP_MM, MARGIN_MM = 8.0, 7.0, 0.0, 6.0


def sheet(markers=MARKERS):
    """-> (A4 portrait page uint8, {id: (cut box x, y, w, h, marker px)}); rows packed left to right."""
    mm2px = DPI / 25.4
    px = lambda mm: round(mm * mm2px)
    W, H = px(A4_MM[1]), px(A4_MM[0])
    page = np.full((H, W), 255, np.uint8)
    q, lab, gap, m = px(QUIET_MM), px(LABEL_MM), px(GAP_MM), px(MARGIN_MM)
    x, y, row_h, placed = m, m, 0, {}
    for mid, mm, use in markers:
        s = px(mm)
        bw, bh = s + 2 * q, s + 2 * q + lab  # cut box: quiet zone all round + label strip at the bottom
        if x + bw > W - m:
            x, y, row_h = m, y + row_h + gap, 0
        if y + bh > H - m:
            raise SystemExit("markers do not fit on one A4 page")
        page[y + q:y + q + s, x + q:x + q + s] = ARUCO.drawMarker(DICT, mid, s, borderBits=1)
        # L-shaped cut marks at the box corners; a closed grey box hides the marker from detectMarkers
        t = px(4)
        for cx, cy, dx, dy in ((x, y, 1, 1), (x + bw, y, -1, 1), (x, y + bh, 1, -1), (x + bw, y + bh, -1, -1)):
            cv2.line(page, (cx, cy), (cx + dx * t, cy), 120, 2)
            cv2.line(page, (cx, cy), (cx, cy + dy * t), 120, 2)
        cv2.putText(page, f"ID {mid} {mm:g}mm {use}", (x + q, y + bh - px(2)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.8 if mm < 80 else 1.0, 0, 2)
        placed[mid] = (x, y, bw, bh, s)
        x, row_h = x + bw + gap, max(row_h, bh)
    cv2.putText(page, "DICT_4X4_50 - print 100 % (actual size), measure the black edge - cut between the corner marks",
                (m, H - px(4)), cv2.FONT_HERSHEY_SIMPLEX, 0.9, 0, 2)
    return page, placed


def cmd_sheet(a):
    from PIL import Image  # PDF carries the physical page size, so "actual size" printing is exact
    a.out.mkdir(parents=True, exist_ok=True)
    page, placed = sheet()
    png = a.out / "aruco_markers_a4.png"
    cv2.imwrite(str(png), page, [cv2.IMWRITE_PNG_COMPRESSION, 9])
    Image.fromarray(page).save(png.with_suffix(".pdf"), resolution=DPI)
    # self-check: every marker decodes back with the right ID and printed size
    _, ids, _ = ARUCO.detectMarkers(page, DICT, parameters=ARUCO.DetectorParameters_create())
    assert ids is not None and sorted(ids.ravel()) == sorted(placed), ids
    for mid, mm, _ in MARKERS:
        x, y, w, h, s = placed[mid]
        assert abs(s / DPI * 25.4 - mm) < 0.1, mid
        for bg in (30, 200):  # the cut card alone on a dark and a light surface, camera-like scale
            card = cv2.copyMakeBorder(page[y:y + h, x:x + w], 300, 300, 300, 300, cv2.BORDER_CONSTANT, value=bg)
            card = cv2.resize(card, None, fx=0.15, fy=0.15, interpolation=cv2.INTER_AREA)
            assert mid in marker_corners(card), (mid, bg)
    print(f"wrote {png} and {png.with_suffix('.pdf')} (1 A4 page, {len(placed)} markers, self-check PASS)")


def bin_roi(corners, K, D, size, marker_m, inset_m=0.0, rim_m=0.0):
    """corners {id: 4x2} with 20, 21, 22 -> (roi [x, y, w, h], 4x2 image quad, side lengths m, corner angle deg).

    Quad through the marker centres (order 21, 20, 4th, 22), each corner pulled inset_m into the bin (negative:
    pushed out). rim_m > 0 appends the same quad lifted rim_m along the plane normal (quad becomes 8x2) and the roi
    covers both. Pixels are on the undistorted grid (K unchanged), like pipeline_node.
    """
    missing = [i for i in (20, 21, 22) if i not in corners]
    if missing:
        raise ValueError(f"bin markers not found: {missing}")
    p = {i: marker_pose(corners[i], marker_m, K, D)[:3, 3] for i in (20, 21, 22)}
    u, v = p[20] - p[21], p[22] - p[21]
    lu, lv = np.linalg.norm(u), np.linalg.norm(v)
    du, dv = u / lu * inset_m, v / lv * inset_m
    quad3 = np.array([p[21] + du + dv, p[20] - du + dv, p[20] + v - du - dv, p[22] + du - dv])
    n = np.cross(u, v)
    n *= (-1 if n @ p[21] > 0 else 1) / np.linalg.norm(n)  # marker plane normal, toward the camera
    if rim_m:
        quad3 = np.vstack([quad3, quad3 + rim_m * n])
    quad = cv2.projectPoints(quad3, np.zeros(3), np.zeros(3), K, None)[0].reshape(-1, 2)
    x0, y0 = np.clip(np.floor(quad.min(0)), 0, None).astype(int)
    x1, y1 = np.minimum(np.ceil(quad.max(0)), np.array(size) - 1).astype(int)
    angle = np.degrees(np.arccos(np.clip(u @ v / (lu * lv), -1, 1)))
    return [int(x0), int(y0), int(x1 - x0), int(y1 - y0)], quad, (lu, lv), angle


def set_roi(txt, roi, poly):
    """yaml text -> same text with roi_px and roi_poly_px set (roi_poly_px added under roi_px when missing)."""
    line = lambda key, vals: f"{key}: [{', '.join(map(str, vals))}]"
    txt, n = re.subn(r"roi_px:\s*\[[^\]]*\]", line("roi_px", roi), txt)
    if n != 1:
        raise ValueError(f"expected one roi_px line, found {n}")
    flat = [int(x) for pt in poly for x in pt]
    txt, n = re.subn(r"roi_poly_px:\s*\[[^\]]*\]", line("roi_poly_px", flat), txt)
    if n == 0:
        txt = re.sub(r"^(\s*)(roi_px:.*)$", lambda m: f"{m[1]}{m[2]}\n{m[1]}{line('roi_poly_px', flat)}", txt,
                     count=1, flags=re.M)
    return txt


def grab(topic):
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    rclpy.init()
    node, got = rclpy.create_node("aruco_grab"), []
    node.create_subscription(Image, topic, got.append, qos_profile_sensor_data)
    for _ in range(500):  # ~5 s
        rclpy.spin_once(node, timeout_sec=0.01)
        if got:
            break
    rclpy.shutdown()
    if not got:
        raise SystemExit(f"no image on {topic}")
    return CvBridge().imgmsg_to_cv2(got[0], "bgr8")


def cmd_bin_roi(a):
    K, D, size = load_intrinsics(a.intrinsics)
    img = cv2.imread(str(a.image)) if a.image else grab(a.topic)
    if img is None or img.shape[1::-1] != tuple(size):
        raise SystemExit(f"image size {None if img is None else img.shape[1::-1]} != intrinsics {size}")
    try:
        roi, quad, (lu, lv), ang = bin_roi(marker_corners(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)), K, D, size,
                                           a.marker_mm / 1000, a.inset_mm / 1000, a.rim_mm / 1000)
    except ValueError as e:
        raise SystemExit(str(e))
    print(f"bin sides 21->20 {lu * 1e3:.0f} mm, 21->22 {lv * 1e3:.0f} mm, corner angle {ang:.1f} deg (want ~90)")
    poly = cv2.convexHull(quad.astype(np.float32)).reshape(-1, 2).round().astype(int)  # bin outline (floor + rim)
    print(f"roi_px: [{', '.join(map(str, roi))}]   ({size[0]}x{size[1]})")
    print(f"roi_poly_px: [{', '.join(str(int(x)) for x in poly.ravel())}]   (outline, pipeline_node)")
    view = cv2.undistort(img, K, D)  # same grid as roi_px
    cv2.polylines(view, list(quad.round().astype(np.int32).reshape(-1, 4, 2)), True, (0, 255, 255), 1)
    cv2.polylines(view, [poly.astype(np.int32)], True, (0, 255, 0), 2)
    cv2.imwrite(str(a.preview), view)
    print(f"wrote {a.preview} (undistorted; yellow = bin quad (+ rim), green = roi_poly_px)")
    if a.config:
        try:
            Path(a.config).write_text(set_roi(Path(a.config).read_text(), roi, poly))
        except ValueError as e:
            raise SystemExit(f"{a.config}: {e}")
        print(f"updated roi_px + roi_poly_px in {a.config}")


def cmd_objects(a):
    import rclpy
    from cv_bridge import CvBridge
    from geometry_msgs.msg import Pose, PoseArray, TransformStamped
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import TransformBroadcaster
    rclpy.init()
    node, bridge, info = rclpy.create_node("aruco_objects"), CvBridge(), [None]
    pub = node.create_publisher(PoseArray, "aruco_objects", 10)
    tfb = TransformBroadcaster(node)
    ids, m = set(a.ids), a.marker_mm / 1000

    def on_image(msg):
        if info[0] is None:
            return
        K, D = np.array(info[0].k).reshape(3, 3), np.array(info[0].d)
        found = {i: c for i, c in marker_corners(bridge.imgmsg_to_cv2(msg, "mono8")).items() if i in ids}
        arr = PoseArray(header=msg.header)
        for i, c in sorted(found.items()):
            T = marker_pose(c, m, K, D)
            if T is None:
                continue
            x, y, z, qx, qy, qz, qw = T_to_pose7(T)
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = x, y, z
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = qx, qy, qz, qw
            arr.poses.append(pose)
            t = TransformStamped(header=msg.header, child_frame_id=f"aruco_{i}")
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
            t.transform.rotation = pose.orientation
            tfb.sendTransform(t)
        pub.publish(arr)

    node.create_subscription(CameraInfo, a.info, lambda msg: info.__setitem__(0, msg), 10)
    node.create_subscription(Image, a.topic, on_image, qos_profile_sensor_data)
    node.get_logger().info(f"markers {sorted(ids)} ({a.marker_mm:g} mm) on {a.topic} -> /aruco_objects + TF aruco_<id>")
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


def cmd_selftest(_a):
    """Bin 400 x 300 mm, 0.75 m below a 640x480 camera, tilted: roi from rendered markers vs truth."""
    rng = np.random.default_rng(0)
    K = np.array([[590.0, 0, 327.0], [0, 590.0, 247.0], [0, 0, 1]])
    D, size, m = np.zeros(5), (640, 480), 0.05
    cam_T_bin = np.eye(4)
    cam_T_bin[:3, :3] = rot(0.15, -0.1, 0.3) @ rot(np.pi, 0, 0)  # bin plane faces the camera
    cam_T_bin[:3, 3] = [-0.05, -0.03, 0.75]
    local = {21: (-0.2, -0.15), 20: (0.2, -0.15), 22: (-0.2, 0.15)}
    corners = {}
    for i, (x, y) in local.items():
        T = cam_T_bin.copy()
        T[:3, 3] = cam_T_bin[:3, :3] @ [x, y, 0] + cam_T_bin[:3, 3]
        corners[i] = marker_corners(render_marker(i, m, K, T, size, rng=rng))[i]
    roi, quad, (lu, lv), ang = bin_roi(corners, K, D, size, m)
    truth3 = (cam_T_bin[:3, :3] @ np.array([[-0.2, -0.15, 0], [0.2, -0.15, 0], [0.2, 0.15, 0], [-0.2, 0.15, 0]]).T).T \
        + cam_T_bin[:3, 3]
    truth = cv2.projectPoints(truth3, np.zeros(3), np.zeros(3), K, D)[0].reshape(4, 2)
    err = np.abs(quad - truth).max()
    print(f"bin-roi: sides {lu * 1e3:.1f}/{lv * 1e3:.1f} mm (400/300), angle {ang:.2f} deg, "
          f"quad error {err:.2f} px, roi {roi}")
    assert err < 2 and abs(lu - 0.4) < 0.005 and abs(lv - 0.3) < 0.005 and abs(ang - 90) < 1
    tx, ty = np.floor(truth.min(0)), np.ceil(truth.max(0))
    assert np.abs(np.array(roi[:2]) - tx).max() <= 2 and np.abs(np.add(roi[:2], roi[2:]) - ty).max() <= 2
    inset, *_ = bin_roi(corners, K, D, size, m, 0.03)
    assert inset[0] > roi[0] and inset[2] < roi[2]
    rim, rq, *_ = bin_roi(corners, K, D, size, m, 0.0, 0.1)
    rim_truth = cv2.projectPoints(truth3 + 0.1 * cam_T_bin[:3, 2], np.zeros(3), np.zeros(3), K, D)[0].reshape(4, 2)
    rerr = np.abs(rq[4:] - rim_truth).max()
    print(f"bin-roi rim 100 mm: quad error {rerr:.2f} px, roi {rim}")
    assert rq.shape == (8, 2) and rerr < 2 and np.abs(rq[:4] - quad).max() < 1e-6
    y = "n:\n  ros__parameters:\n    roi_px: [1, 2, 3, 4]   # note\n    ratio: 0.75\n"
    y1 = set_roi(y, [5, 6, 7, 8], [[1, 2], [3, 4], [5, 6]])
    assert "    roi_px: [5, 6, 7, 8]   # note\n    roi_poly_px: [1, 2, 3, 4, 5, 6]\n    ratio" in y1, y1
    y2 = set_roi(y1, [0, 0, 9, 9], [[0, 0], [9, 0], [9, 9]])
    assert y2.count("roi_poly_px") == 1 and "roi_poly_px: [0, 0, 9, 0, 9, 9]" in y2 and "roi_px: [0, 0, 9, 9]" in y2
    try:
        bin_roi({20: corners[20]}, K, D, size, m)
        raise AssertionError("missing markers not reported")
    except ValueError:
        pass
    print("SELFTEST PASS")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("sheet")
    p.add_argument("--out", type=Path, default=Path(__file__).resolve().parent.parent / "data/aruco")
    root = Path(__file__).resolve().parent.parent
    p = sub.add_parser("bin-roi")
    p.add_argument("--image", type=Path, help="saved colour frame (default: grab one from --topic)")
    p.add_argument("--topic", default="/camera/rgb/image_raw")
    p.add_argument("--intrinsics", default=str(root / "data/calib/astra_color_640x480.yaml"))
    p.add_argument("--marker-mm", type=float, default=46.0, help="measured black edge (printed copy: 46)")
    p.add_argument("--inset-mm", type=float, default=0.0,
                   help="pull each corner this far into the bin (negative = out; floor markers: ~-28)")
    p.add_argument("--rim-mm", type=float, default=0.0,
                   help="also cover the rim this far above the markers (floor markers: bin height ~129)")
    p.add_argument("--config", help="yaml whose roi_px line is rewritten")
    p.add_argument("--preview", type=Path, default=root / "data/aruco/bin_roi_preview.png")
    p = sub.add_parser("objects")
    p.add_argument("--topic", default="/camera/rgb/image_raw")
    p.add_argument("--info", default="/camera/rgb/camera_info", help="must carry the calibrated K/D")
    p.add_argument("--ids", type=int, nargs="+", default=[30, 31, 32, 33])
    p.add_argument("--marker-mm", type=float, default=46.0, help="measured black edge (printed copy: 46)")
    sub.add_parser("selftest")
    a = ap.parse_args()
    {"sheet": cmd_sheet, "bin-roi": cmd_bin_roi, "objects": cmd_objects, "selftest": cmd_selftest}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
