#!/usr/bin/env python3
"""ChArUco camera intrinsics + eye-to-hand calibration (fixed camera, board on the J6 flange).

  board       write the A4 board (PNG, 300 dpi, print at 100 %)
  capture     live view; SPACE saves image (+ base_link->ee_link TF with --robot), q quits
  intrinsics  folder of images -> ROS camera_info yaml (for astra color_info_url)
  handeye     folder of robot samples -> base_link -> camera optical frame
              (--marker-id/--marker-mm: one ArUco on the flange instead of the board, also for capture)
  selftest    synthetic images/poses through the same code paths (no camera, no robot)

OpenCV 4.6 legacy aruco API (Ubuntu 24.04). Newer OpenCV draws a different ChArUco layout
for even row counts: regenerate the board if OpenCV changes.
"""
import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

ARUCO = cv2.aruco
DICT = ARUCO.getPredefinedDictionary(ARUCO.DICT_4X4_50)
SQUARES = (7, 5)                 # x, y squares; 7*36 x 5*36 = 252 x 180 mm on A4 landscape
SQUARE_MM, MARKER_MM = 36.0, 27.0
A4_MM, DPI = (297.0, 210.0), 300
MIN_CORNERS = 8                  # charuco corners needed for a pose / calibration view


def make_board(square_mm=SQUARE_MM):
    s = square_mm / 1000.0
    return ARUCO.CharucoBoard_create(SQUARES[0], SQUARES[1], s, s * MARKER_MM / SQUARE_MM, DICT)


def detect(gray, board):
    """-> (charuco_corners, charuco_ids) or (None, None)."""
    corners, ids, _ = ARUCO.detectMarkers(gray, DICT, parameters=ARUCO.DetectorParameters_create())
    if ids is None or len(ids) < 2:
        return None, None
    n, cc, ci = ARUCO.interpolateCornersCharuco(corners, ids, gray, board)
    return (cc, ci) if n and n >= MIN_CORNERS else (None, None)


def board_pose(gray, board, K, D):
    """-> 4x4 T_cam_board (m) or None."""
    cc, ci = detect(gray, board)
    if cc is None:
        return None
    ok, rvec, tvec = ARUCO.estimatePoseCharucoBoard(cc, ci, board, K, D, None, None)
    if not ok:
        return None
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(rvec)[0]
    T[:3, 3] = tvec.ravel()
    return T


def marker_corners(gray):
    """-> {id: 4x2 corners (TL, TR, BR, BL)} for every DICT marker in view."""
    prm = ARUCO.DetectorParameters_create()
    prm.cornerRefinementMethod = ARUCO.CORNER_REFINE_SUBPIX  # synthetic 100 mm @0.75 m: median 7.8 -> 2.7 mm
    prm.minMarkerDistanceRate = 0.01  # default 0.05 drops a marker whose cut card edge is < ~1/20 perimeter away
    corners, ids, _ = ARUCO.detectMarkers(gray, DICT, parameters=prm)
    out = {}
    for i, c in zip([] if ids is None else ids.ravel(), corners):
        c = c.reshape(4, 2)  # same ID twice: keep the larger square (synthetic: the smaller one was off ~100 mm)
        if int(i) not in out or cv2.arcLength(c, True) > cv2.arcLength(out[int(i)], True):
            out[int(i)] = c
    return out


def marker_pose(corners, size_m, K, D):
    """4x2 corners -> 4x4 T_cam_marker (m); marker x right, y up, z towards the camera."""
    h = size_m / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])
    ok, rvec, tvec = cv2.solvePnP(obj, corners.astype(np.float64), K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(rvec)[0]
    T[:3, 3] = tvec.ravel()
    return T


# ---------------------------------------------------------------- board
def cmd_board(a):
    mm2px = DPI / 25.4
    page = np.full((round(A4_MM[1] * mm2px), round(A4_MM[0] * mm2px)), 255, np.uint8)
    size = (round(SQUARES[0] * SQUARE_MM * mm2px), round(SQUARES[1] * SQUARE_MM * mm2px))
    img = make_board().draw(size, marginSize=0, borderBits=1)
    y0, x0 = (page.shape[0] - size[1]) // 2, (page.shape[1] - size[0]) // 2
    page[y0:y0 + size[1], x0:x0 + size[0]] = img
    txt = (f"ChArUco DICT_4X4_50 {SQUARES[0]}x{SQUARES[1]} square {SQUARE_MM:g} mm marker {MARKER_MM:g} mm"
           " - print 100%, measure one square")
    cv2.putText(page, txt, (x0, y0 + size[1] + round(6 * mm2px)), cv2.FONT_HERSHEY_SIMPLEX, 1.2, 0, 2)
    cv2.imwrite(str(a.out), page, [cv2.IMWRITE_PNG_COMPRESSION, 9])
    print(f"wrote {a.out} ({page.shape[1]}x{page.shape[0]} px = A4 landscape at {DPI} dpi)")
    from PIL import Image  # PDF carries the physical page size, so "actual size" printing is exact
    Image.fromarray(page).save(a.out.with_suffix(".pdf"), resolution=DPI)
    print(f"wrote {a.out.with_suffix('.pdf')} (print at 100 % / actual size)")


# ---------------------------------------------------------------- capture
def cmd_capture(a):
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    rclpy.init()
    node = rclpy.create_node("charuco_capture")
    bridge, latest = CvBridge(), [None]
    node.create_subscription(Image, a.topic, lambda m: latest.__setitem__(0, m), qos_profile_sensor_data)
    if a.robot:
        import tf2_ros
        buf = tf2_ros.Buffer()
        # own node + thread: on the image node, spin_once took 1 message per frame and /tf fell ~4 s behind
        from sensor_msgs.msg import JointState
        tf_node, joints = rclpy.create_node("charuco_capture_tf"), {}
        # joint angles too, for checking FK joint by joint (latest message: the arm is still when saving)
        tf_node.create_subscription(JointState, "/joint_states", lambda m: joints.update(zip(m.name, m.position)), 10)
        tf_listener = tf2_ros.TransformListener(buf, tf_node, spin_thread=True)  # noqa: F841
    board, out = make_board(a.square_mm), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    n = len(list(out.glob("*.png")))
    print(f"saving to {out}; SPACE=save, q=quit" + (" (robot: hold still before saving)" if a.robot else ""))
    while True:
        rclpy.spin_once(node, timeout_sec=0.01)
        if latest[0] is None:
            if cv2.waitKey(30) & 0xFF == ord("q"):
                break
            continue
        msg = latest[0]
        img = bridge.imgmsg_to_cv2(msg, "bgr8")
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        view = img.copy()
        if a.marker_id is None:
            cc, ci = detect(gray, board)
            if cc is not None:
                ARUCO.drawDetectedCornersCharuco(view, cc, ci)
        else:  # one flange marker: its 4 corners stand in for the board corners
            c = marker_corners(gray).get(a.marker_id)
            cc = None if c is None else c.reshape(-1, 1, 2)
            if cc is not None:
                ARUCO.drawDetectedMarkers(view, [c.reshape(1, 4, 2)], np.array([[a.marker_id]]))
        cv2.putText(view, f"{0 if cc is None else len(cc)} corners  saved {n}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0) if cc is not None else (0, 0, 255), 2)
        cv2.imshow("charuco_capture", view)
        key = cv2.waitKey(30) & 0xFF
        if key == ord("q"):
            break
        if key != ord(" "):
            continue
        if cc is None:
            print("not saved: board/marker not detected")
            continue
        sample = {"frame_id": msg.header.frame_id, "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9}
        if a.robot:
            try:  # pose at the image stamp; the arm must be still anyway
                t = buf.lookup_transform("base_link", "ee_link", msg.header.stamp,
                                         rclpy.duration.Duration(seconds=0.5)).transform
            except Exception as e:  # noqa: BLE001 - report and keep capturing
                print(f"not saved: TF base_link->ee_link unavailable ({e})")
                continue
            sample["base_T_ee"] = [t.translation.x, t.translation.y, t.translation.z,
                                   t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w]
            sample["joints"] = dict(joints)
        cv2.imwrite(str(out / f"{n:03d}.png"), img)
        (out / f"{n:03d}.json").write_text(json.dumps(sample))
        n += 1
        print(f"saved {n}: {len(cc)} corners")
    cv2.destroyAllWindows()
    rclpy.shutdown()  # stops the TF listener thread, else the process never exits


# ---------------------------------------------------------------- intrinsics
def calibrate_intrinsics(images, board, flags=0):
    """images: list of gray arrays -> (rms_px, K, D, size, used)."""
    cc_all, ci_all = [], []
    for g in images:
        cc, ci = detect(g, board)
        if cc is not None:
            cc_all.append(cc)
            ci_all.append(ci)
    if len(cc_all) < 10:
        raise SystemExit(f"only {len(cc_all)} usable views; need >= 10 (vary tilt, distance, image corners)")
    size = images[0].shape[::-1]
    rms, K, D, _, _ = ARUCO.calibrateCameraCharuco(cc_all, ci_all, board, size, None, None, flags=flags)
    return rms, K, D.ravel()[:5], size, len(cc_all)


def ros_camera_yaml(K, D, size, name="rgb_camera"):
    P = np.hstack([K, np.zeros((3, 1))])
    m = lambda r, c, d: {"rows": r, "cols": c, "data": [float(x) for x in np.ravel(d)]}
    return {"image_width": int(size[0]), "image_height": int(size[1]), "camera_name": name,
            "camera_matrix": m(3, 3, K), "distortion_model": "plumb_bob",
            "distortion_coefficients": m(1, 5, D), "rectification_matrix": m(3, 3, np.eye(3)),
            "projection_matrix": m(3, 4, P)}


def load_intrinsics(path):
    c = yaml.safe_load(Path(path).read_text())
    return (np.array(c["camera_matrix"]["data"]).reshape(3, 3),
            np.array(c["distortion_coefficients"]["data"]), (c["image_width"], c["image_height"]))


def cmd_intrinsics(a):
    files = sorted(Path(a.images).glob("*.png"))
    imgs = [cv2.imread(str(f), cv2.IMREAD_GRAYSCALE) for f in files]
    rms, K, D, size, used = calibrate_intrinsics(imgs, make_board(a.square_mm), cv2.CALIB_FIX_K3 if a.fix_k3 else 0)
    Path(a.out).write_text(yaml.safe_dump(ros_camera_yaml(K, D, size), sort_keys=False))
    print(f"{used}/{len(files)} views, RMS reprojection {rms:.3f} px (want < 0.5)")
    print(f"fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} cx {K[0, 2]:.1f} cy {K[1, 2]:.1f}  D {np.round(D, 4).tolist()}")
    print(f"wrote {a.out}  -> start_camera.sh color_info_url:=file://{Path(a.out).resolve()}")


# ---------------------------------------------------------------- hand-eye
def pose7_to_T(p):
    T = np.eye(4)
    x, y, z, w = p[3:]
    T[:3, :3] = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                          [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                          [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    T[:3, 3] = p[:3]
    return T


def T_to_pose7(T):
    R = T[:3, :3]
    w = np.sqrt(max(1e-12, 1 + np.trace(R))) / 2
    q = [(R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w]
    return list(T[:3, 3]) + list(np.array(q) / np.linalg.norm(q))


def solve_eye_to_hand(base_T_ee, cam_T_board):
    """Fixed camera, board on the flange. -> (base_T_cam, ee_T_board, spread_mm, spread_deg).

    Eye-to-hand trick for cv2.calibrateHandEye: pass ee_T_base as 'gripper2base'; the result is base_T_cam.
    """
    inv = [np.linalg.inv(T) for T in base_T_ee]
    R, t = cv2.calibrateHandEye([T[:3, :3] for T in inv], [T[:3, 3] for T in inv],
                                [T[:3, :3] for T in cam_T_board], [T[:3, 3] for T in cam_T_board],
                                method=cv2.CALIB_HAND_EYE_PARK)
    base_T_cam = np.eye(4)
    base_T_cam[:3, :3], base_T_cam[:3, 3] = R, t.ravel()
    # Consistency: each sample implies ee_T_board; its spread is the calibration residual.
    eb = [np.linalg.inv(be) @ base_T_cam @ cb for be, cb in zip(base_T_ee, cam_T_board)]
    mean_t = np.mean([T[:3, 3] for T in eb], axis=0)
    spread_mm = max(np.linalg.norm(T[:3, 3] - mean_t) for T in eb) * 1e3
    R0 = eb[0][:3, :3]
    spread_deg = max(np.degrees(np.arccos(np.clip((np.trace(R0.T @ T[:3, :3]) - 1) / 2, -1, 1))) for T in eb)
    ee_T_board = eb[0].copy()
    ee_T_board[:3, 3] = mean_t
    return base_T_cam, ee_T_board, spread_mm, spread_deg


def cmd_handeye(a):
    K, D, _ = load_intrinsics(a.intrinsics)
    board = make_board(a.square_mm)
    if a.marker_id is None:
        pose = lambda g: board_pose(g, board, K, D)
    else:
        def pose(g):
            c = marker_corners(g).get(a.marker_id)
            return None if c is None else marker_pose(c, a.marker_mm / 1000, K, D)
    be, cb, frame = [], [], None
    for js in sorted(Path(a.samples).glob("*.json")):
        s = json.loads(js.read_text())
        if "base_T_ee" not in s:
            continue
        T = pose(cv2.imread(str(js.with_suffix(".png")), cv2.IMREAD_GRAYSCALE))
        if T is None:
            print(f"skip {js.stem}: board not found")
            continue
        be.append(pose7_to_T(s["base_T_ee"]))
        cb.append(T)
        frame = s["frame_id"]
    if len(be) < 8:
        raise SystemExit(f"only {len(be)} robot samples; need >= 8 with varied J4/J5/J6 orientations")
    if a.marker_id is not None and len(be) < 25:
        print(f"warning: {len(be)} samples; one marker needs ~30 (synthetic: 15 -> ~6 mm, 30 -> ~4 mm error)")
    base_T_cam, ee_T_board, smm, sdeg = solve_eye_to_hand(be, cb)
    p = [float(v) for v in T_to_pose7(base_T_cam)]  # numpy floats break yaml.safe_dump
    res = {"parent": "base_link", "child": frame, "xyz": p[:3], "xyzw": p[3:], "samples": len(be),
           "spread_mm": float(smm), "spread_deg": float(sdeg),
           "ee_T_board_xyz": [float(v) for v in ee_T_board[:3, 3]]}
    Path(a.out).write_text(yaml.safe_dump(res, sort_keys=False))
    print(f"{len(be)} samples; ee->board consistency spread {smm:.1f} mm / {sdeg:.2f} deg (want < ~3 mm / 0.5 deg)")
    print("ros2 run tf2_ros static_transform_publisher --x {:.5f} --y {:.5f} --z {:.5f} "
          "--qx {:.6f} --qy {:.6f} --qz {:.6f} --qw {:.6f} --frame-id base_link --child-frame-id {}"
          .format(*p, frame))
    print(f"wrote {a.out}")


# ---------------------------------------------------------------- selftest
def render(board, K, T_cam_board, size, blur=0.8, noise=2.0, rng=None):
    """Synthetic camera image of the board at pose T_cam_board (planar homography)."""
    sx, sy = SQUARES[0] * board.getSquareLength(), SQUARES[1] * board.getSquareLength()
    ppm = 4000  # board texture px per metre
    tex = board.draw((round(sx * ppm), round(sy * ppm)), marginSize=0, borderBits=1)
    pad = 40  # white border so markers at the edge stay detectable
    tex = cv2.copyMakeBorder(tex, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
    # texture px (u, v) -> board metres; OpenCV 4.6 board frame has y down like the image.
    S = np.array([[1 / ppm, 0, -pad / ppm], [0, 1 / ppm, -pad / ppm], [0, 0, 1]])
    Hb = K @ np.column_stack([T_cam_board[:3, 0], T_cam_board[:3, 1], T_cam_board[:3, 3]])
    img = cv2.warpPerspective(tex, Hb @ S, size, flags=cv2.INTER_AREA, borderValue=110)
    img = cv2.GaussianBlur(img, (0, 0), blur)
    rng = rng or np.random.default_rng(0)
    return np.clip(img + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)


def render_marker(mid, size_m, K, T_cam_marker, size, blur=0.8, noise=2.0, rng=None):
    """Synthetic camera image of one marker (marker_pose frame: centred, y up) on a white card."""
    ppm, pad = 4000, 200
    tex = ARUCO.drawMarker(DICT, mid, round(size_m * ppm), borderBits=1)
    tex = cv2.copyMakeBorder(tex, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
    h = size_m / 2
    S = np.array([[1 / ppm, 0, -pad / ppm - h], [0, -1 / ppm, pad / ppm + h], [0, 0, 1]])
    Hm = K @ np.column_stack([T_cam_marker[:3, 0], T_cam_marker[:3, 1], T_cam_marker[:3, 3]])
    img = cv2.warpPerspective(tex, Hm @ S, size, flags=cv2.INTER_AREA, borderValue=110)
    img = cv2.GaussianBlur(img, (0, 0), blur)
    rng = rng or np.random.default_rng(0)
    return np.clip(img + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)


def rot(rx, ry, rz):
    return cv2.Rodrigues(np.array([rx, ry, rz], float))[0]


def cmd_selftest(_a):
    rng = np.random.default_rng(1)
    size = (1280, 720)
    K = np.array([[1000.0, 0, 640.0], [0, 1000.0, 360.0], [0, 0, 1]])
    board = make_board()
    sx, sy = SQUARES[0] * board.getSquareLength(), SQUARES[1] * board.getSquareLength()
    centre = np.array([sx / 2, sy / 2, 0])

    def view(dist, tilt):  # board centred-ish in view, tilted, at distance dist
        T = np.eye(4)
        T[:3, :3] = rot(*tilt)  # board z points away from the camera = printed side faces it
        T[:3, 3] = np.array([rng.uniform(-0.15, 0.15), rng.uniform(-0.08, 0.08), dist]) - T[:3, :3] @ centre
        return T

    # 1) intrinsics: 15 synthetic views, recover fx/cx within 1 %
    imgs = [render(board, K, view(rng.uniform(0.6, 1.0), rng.uniform(-0.5, 0.5, 3)), size, rng=rng)
            for _ in range(15)]
    rms, K2, _, _, used = calibrate_intrinsics(imgs, board)
    print(f"intrinsics: {used}/15 views, rms {rms:.3f} px, fx {K2[0, 0]:.1f} (1000) cx {K2[0, 2]:.1f} (640)")
    assert used >= 12 and abs(K2[0, 0] - 1000) < 10 and abs(K2[0, 2] - 640) < 10 and abs(K2[1, 2] - 360) < 10

    # 2) single-image board pose at ~0.9 m, A4 board: position error
    T = view(0.9, (0.3, -0.2, 0.1))
    Te = board_pose(render(board, K, T, size, rng=rng), board, K, np.zeros(5))
    err = np.linalg.norm(Te[:3, 3] - T[:3, 3]) * 1e3
    print(f"board pose at 0.9 m: position error {err:.2f} mm")
    assert err < 5

    # 3) eye-to-hand from rendered images: known base_T_cam / ee_T_board
    base_T_cam = np.eye(4)
    base_T_cam[:3, :3] = rot(0, 0, np.pi / 2) @ rot(-2.3, 0, 0)  # camera looking down/back at the arm
    base_T_cam[:3, 3] = [0.35, -0.6, 0.75]
    ee_T_board = np.eye(4)
    ee_T_board[:3, :3] = rot(np.pi, 0, 0)
    ee_T_board[:3, 3] = [-sx / 2, sy / 2, 0.01]  # board centred on the flange, 10 mm plate
    be, cb, truth = [], [], []
    while len(be) < 15:
        # a flange pose that puts the board 0.6-1 m in front of the camera, varied orientation
        cam_T_board = view(rng.uniform(0.6, 1.0), rng.uniform(-0.45, 0.45, 3))
        b_T_e = base_T_cam @ cam_T_board @ np.linalg.inv(ee_T_board)
        b_T_e[:3, 3] += rng.normal(0, 0.0005, 3)  # 0.5 mm robot pose error
        Te = board_pose(render(board, K, cam_T_board, size, rng=rng), board, K, np.zeros(5))
        if Te is not None:
            be.append(b_T_e)
            cb.append(Te)
            truth.append(cam_T_board)
    est, _, smm, sdeg = solve_eye_to_hand(be, cb)
    terr = np.linalg.norm(est[:3, 3] - base_T_cam[:3, 3]) * 1e3
    rerr = np.degrees(np.arccos(np.clip((np.trace(est[:3, :3].T @ base_T_cam[:3, :3]) - 1) / 2, -1, 1)))
    print(f"eye-to-hand (15 rendered samples): base->camera error {terr:.2f} mm / {rerr:.3f} deg, "
          f"spread {smm:.1f} mm / {sdeg:.2f} deg")
    assert terr < 5 and rerr < 0.5

    # 4) eye-to-hand with one 100 mm flange marker, 640x480 Astra-like camera.
    # Sweep (10 seeds): 15 samples median 5.9 / max 10.8 mm, 30 samples 4.0 / 6.8 mm -> capture ~30.
    K4 = np.array([[590.0, 0, 327.0], [0, 590.0, 247.0], [0, 0, 1]])
    mk = 0.10
    ee_T_m = np.eye(4)
    ee_T_m[:3, :3] = rot(np.pi, 0, 0)
    ee_T_m[:3, 3] = [0, 0, 0.01]
    be, cm = [], []
    for _ in range(200):
        if len(be) == 30:
            break
        c_T_m = np.eye(4)
        c_T_m[:3, :3] = rot(*rng.uniform(-0.6, 0.6, 3)) @ rot(np.pi, 0, 0)  # marker z faces the camera
        c_T_m[:3, 3] = [rng.uniform(-0.1, 0.1), rng.uniform(-0.08, 0.08), rng.uniform(0.6, 0.9)]
        b_T_e = base_T_cam @ c_T_m @ np.linalg.inv(ee_T_m)
        b_T_e[:3, 3] += rng.normal(0, 0.0005, 3)
        c = marker_corners(render_marker(7, mk, K4, c_T_m, (640, 480), rng=rng)).get(7)
        if c is not None:
            be.append(b_T_e)
            cm.append(marker_pose(c, mk, K4, np.zeros(5)))
    est, _, smm, sdeg = solve_eye_to_hand(be, cm)
    terr = np.linalg.norm(est[:3, 3] - base_T_cam[:3, 3]) * 1e3
    rerr = np.degrees(np.arccos(np.clip((np.trace(est[:3, :3].T @ base_T_cam[:3, :3]) - 1) / 2, -1, 1)))
    print(f"eye-to-hand (one 100 mm marker, {len(be)} samples, 640x480): error {terr:.2f} mm / {rerr:.3f} deg, "
          f"spread {smm:.1f} mm / {sdeg:.2f} deg")
    assert terr < 10 and rerr < 1.0

    # 5) pose7 round trip
    p = T_to_pose7(base_T_cam)
    assert np.allclose(pose7_to_T(p), base_T_cam, atol=1e-9)
    print("SELFTEST PASS")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    root = Path(__file__).resolve().parent.parent
    p = sub.add_parser("board")
    p.add_argument("--out", type=Path, default=root / "data/calib/charuco_a4_7x5_36mm.png")
    p = sub.add_parser("capture")
    p.add_argument("--topic", default="/camera/rgb/image_raw")
    p.add_argument("--out", default=str(root / "data/calib/intrinsics"))
    p.add_argument("--robot", action="store_true", help="also save TF base_link->ee_link (hand-eye samples)")
    p.add_argument("--square-mm", type=float, default=SQUARE_MM, help="measured printed square size")
    p.add_argument("--marker-id", type=int, help="single flange ArUco (DICT_4X4_50) instead of the board")
    p = sub.add_parser("intrinsics")
    p.add_argument("--images", default=str(root / "data/calib/intrinsics"))
    p.add_argument("--out", default=str(root / "data/calib/astra_color_1280x720.yaml"))
    p.add_argument("--square-mm", type=float, default=SQUARE_MM)
    p.add_argument("--fix-k3", action="store_true", help="k3 = 0 (2 radial terms) when edge coverage is thin")
    p = sub.add_parser("handeye")
    p.add_argument("--samples", default=str(root / "data/calib/handeye"))
    p.add_argument("--intrinsics", default=str(root / "data/calib/astra_color_640x480.yaml"))
    p.add_argument("--out", default=str(root / "data/calib/base_to_camera.yaml"))
    p.add_argument("--square-mm", type=float, default=SQUARE_MM)
    p.add_argument("--marker-id", type=int, help="single flange ArUco instead of the board (same as capture)")
    p.add_argument("--marker-mm", type=float, default=92.0, help="measured black edge of the flange marker (printed copy: 92)")
    sub.add_parser("selftest")
    a = ap.parse_args()
    if getattr(a, "out", None):
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    {"board": cmd_board, "capture": cmd_capture, "intrinsics": cmd_intrinsics,
     "handeye": cmd_handeye, "selftest": cmd_selftest}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
