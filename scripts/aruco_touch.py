#!/usr/bin/env python3
"""Pick-accuracy check: ArUco objects 30-33 lying in the bin -> world (data/calib/camera_world.yaml) -> the flange
(ee_link) hovers above each marker centre; measure the flange-centre to marker-centre offset with a ruler.

Needs: homed `demo.launch.py backend:=mks`, camera (scripts/start_camera.sh ... color_info_url:=...), ChArUco board
REMOVED from the flange. Each motion waits for Enter (Ctrl+C = stop asking; E-stop for the robot).
Motions: Pilz PTP to rim + 100 mm above the marker, Pilz LIN straight down to --height-mm, LIN back up. 10 % speed.
  python3 scripts/aruco_touch.py --plan-only      # detect + IK + plan only, the robot never moves
  python3 scripts/aruco_touch.py                  # real run
Motor/cover meshes have no collision geometry in the URDF: keep markers >= 60 mm from the bin walls.
"""
import argparse
from pathlib import Path

import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
from moveit_msgs.srv import GetPositionIK
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from charuco_calib import marker_corners, marker_pose

ROOT = Path(__file__).resolve().parents[1]
# shortcut: camera_link -> camera_color_optical_frame fixed to the driver TF read 2026-12-11 (identity + optical
# rotation); look it up on /tf instead if the driver ever publishes real depth->color extrinsics.
LINK_TO_OPTICAL = Rotation.from_quat([-0.5, 0.5, -0.5, 0.5]).as_matrix()
RIM_Z = 0.135  # bin wall top in world (ar.urdf.xacro bin: walls 0.135 high on z 0)
DOWN = [1.0, 0.0, 0.0, 0.0]  # ee_link z (out of the flange) pointing at -world z
JOINTS = [f"joint_{i}" for i in range(1, 7)]


def world_T_optical():
    c = yaml.safe_load((ROOT / "data/calib/camera_world.yaml").read_text())
    assert c["parent"] == "world" and c["child"] == "camera_link", c
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(c["xyzw"]).as_matrix() @ LINK_TO_OPTICAL
    T[:3, 3] = c["xyz"]
    assert T[2, 2] < -0.5, "optical axis must look down at the bin; frame convention is wrong"
    return T


def bin_box():
    p = yaml.safe_load((ROOT / "src/ar4_perception/config/pipeline.yaml").read_text())["ar4_pipeline"]["ros__parameters"]
    assert p["bin_crop_frame"] == "world"
    return np.array(p["bin_crop_m"][:3]), np.array(p["bin_crop_m"][3:])


class Touch:
    def __init__(self, a):
        self.a, self.node = a, rclpy.create_node("aruco_touch")
        self.ik = self.node.create_client(GetPositionIK, "/compute_ik")
        self.move = ActionClient(self.node, MoveGroup, "/move_action")
        self.tf = Buffer()
        TransformListener(self.tf, self.node)

    def wait(self, fut, timeout_s=30.0):
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout_s)
        if not fut.done():
            raise SystemExit(f"no answer from MoveIt within {timeout_s:.0f} s")
        return fut.result()

    def detect(self):
        """-> {id: (median world xyz, spread mm, frames)} from up to --frames camera frames."""
        bridge, info, seen = CvBridge(), [None], {}
        Tw = world_T_optical()

        def on_image(msg):
            if info[0] is None:
                return
            K, D = np.array(info[0].k).reshape(3, 3), np.array(info[0].d)
            for i, c in marker_corners(bridge.imgmsg_to_cv2(msg, "mono8")).items():
                T = marker_pose(c, self.a.marker_mm / 1000, K, D) if i in self.a.ids else None
                if T is not None:
                    seen.setdefault(i, []).append((Tw @ T)[:3, 3])
            info.append(1)  # frame counter

        s1 = self.node.create_subscription(CameraInfo, "/camera/rgb/camera_info", lambda m: info.__setitem__(0, m), 10)
        s2 = self.node.create_subscription(Image, "/camera/rgb/image_raw", on_image, qos_profile_sensor_data)
        end = self.node.get_clock().now().nanoseconds + 10e9
        while len(info) - 1 < self.a.frames and self.node.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self.node, timeout_sec=0.5)
        self.node.destroy_subscription(s1)
        self.node.destroy_subscription(s2)
        if len(info) - 1 == 0:
            raise SystemExit("no camera frames on /camera/rgb/image_raw (is the camera running?)")
        out = {}
        for i, ps in sorted(seen.items()):
            ps = np.array(ps)
            med = np.median(ps, axis=0)
            out[i] = (med, 1000 * np.linalg.norm(ps - med, axis=1).max(), len(ps))
        return out, len(info) - 1

    def solve_ik(self, xyz, seed):
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name, r.ik_link_name, r.avoid_collisions = "ar_manipulator", "ee_link", True
        r.timeout.sec = 1
        if seed is None:
            r.robot_state.is_diff = True  # seed = current robot state
        else:
            r.robot_state.joint_state.name, r.robot_state.joint_state.position = JOINTS, list(seed)
        r.pose_stamped = PoseStamped()
        r.pose_stamped.header.frame_id = "world"
        p = r.pose_stamped.pose
        p.position.x, p.position.y, p.position.z = map(float, xyz)
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = DOWN
        res = self.wait(self.ik.call_async(req))
        if res.error_code.val != 1:
            return None
        js = res.solution.joint_state
        return [js.position[js.name.index(j)] for j in JOINTS]

    def go(self, joints, planner, start, plan_only):
        """-> True when MoveIt planned (and, unless plan_only, executed) the motion."""
        g = MoveGroup.Goal()
        q = g.request
        q.group_name, q.pipeline_id, q.planner_id = "ar_manipulator", "pilz", planner
        q.num_planning_attempts, q.allowed_planning_time = 1, 5.0
        q.max_velocity_scaling_factor = q.max_acceleration_scaling_factor = self.a.speed
        if start is None or not plan_only:
            q.start_state.is_diff = True  # executing: always from where the robot really is
        else:
            q.start_state.joint_state.name, q.start_state.joint_state.position = JOINTS, list(start)
        q.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=j, position=float(v), tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0)
            for j, v in zip(JOINTS, joints)])]
        g.planning_options.plan_only = plan_only
        h = self.wait(self.move.send_goal_async(g))
        if not h.accepted:
            raise SystemExit("MoveIt rejected the goal")
        # includes the motion: long enough for 450 deg at the scaled 15 deg/s limit (joint_limits.yaml)
        return self.wait(h.get_result_async(), 30.0 / self.a.speed).result.error_code.val == 1

    def flange(self):
        end = self.node.get_clock().now().nanoseconds + 1.5e9  # let the arm settle and TF catch up
        while self.node.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        t = self.tf.lookup_transform("world", "ee_link", rclpy.time.Time()).transform.translation
        return np.array([t.x, t.y, t.z])

    def run(self):
        if not self.ik.wait_for_service(timeout_sec=10) or not self.move.wait_for_server(timeout_sec=10):
            raise SystemExit("MoveIt (/compute_ik, /move_action) not up: start demo.launch.py and finish homing")
        lo, hi = bin_box()
        found, n = self.detect()
        print(f"{n} frames; markers {sorted(found)} of {self.a.ids}")
        rows = []
        for i, (p, spread, k) in found.items():
            print(f"\naruco_{i}: world ({p[0]:+.4f}, {p[1]:+.4f}, {p[2]:+.4f}) m, {k}/{n} frames, spread {spread:.1f} mm")
            if not (np.all(p[:2] >= lo[:2]) and np.all(p[:2] <= hi[:2]) and lo[2] <= p[2] <= RIM_Z):
                print("  outside the bin (bin_crop_m) -> skipped")
                continue
            app = p + [0, 0, max(self.a.approach_mm / 1000, RIM_Z + 0.1 - p[2])]
            dn = p + [0, 0, self.a.height_mm / 1000]
            q_app = self.solve_ik(app, None)
            q_dn = q_app and self.solve_ik(dn, q_app)
            if q_dn is None:
                print("  no collision-free IK with the flange pointing down -> skipped")
                continue
            prev = None
            for label, q, planner in (("above rim", q_app, "PTP"), ("down", q_dn, "LIN"), ("up", q_app, "LIN")):
                if planner == "LIN" and not self.go(q, "LIN", prev, True):
                    if max(abs(q[3] - prev[3]), abs(q[5] - prev[5])) > 0.02:
                        print(f"  {label}: no straight path and the wrist would turn -> rest of aruco_{i} skipped")
                        break
                    # LIN fails where J5 crosses 0 (wrist singularity, markers near the robot side). With J4/J6 fixed
                    # the joint path keeps the flange pointing down; it bows sideways (27 mm for aruco_32, 2026-12-11).
                    planner = "PTP"
                    print(f"  {label}: straight line crosses the wrist singularity -> PTP (flange stays down, path bows)")
                if not self.a.plan_only:
                    input(f"  Enter = move {label} (aruco_{i}), Ctrl+C = stop ")
                if not self.go(q, planner, prev, self.a.plan_only):
                    raise SystemExit(f"{planner} {label} failed (see move_group log); stopping, nothing more is sent")
                prev = q
                print(f"  {label}: {'planned' if self.a.plan_only else 'done'}")
                if label == "down" and not self.a.plan_only:
                    f = self.flange()
                    d = 1000 * (f - dn)
                    print(f"  flange FK ({f[0]:+.4f}, {f[1]:+.4f}, {f[2]:+.4f}), FK - target {d.round(1)} mm"
                          " -> now measure flange centre vs marker centre (x, y) with a ruler")
                    rows.append((i, p, d))
        if rows:
            print("\nid   marker world (m)             FK - target (mm)")
            for i, p, d in rows:
                print(f"{i:<4} ({p[0]:+.4f}, {p[1]:+.4f}, {p[2]:+.4f})   {d.round(1)}")


def roi_view(a):
    """Live bin-ROI check on the undistorted colour image, as the pipeline sees it (no robot needed).
    green = roi_poly_px (pipeline.yaml; drag a corner, s = save, r = reload), yellow/orange = bin_crop_m at the floor /
    rim through camera_world.yaml, cyan = ArUco markers with world xyz and in/out of both. q / Esc = quit."""
    import re
    import cv2
    cfg = ROOT / "src/ar4_perception/config/pipeline.yaml"
    params = yaml.safe_load(cfg.read_text())["ar4_pipeline"]["ros__parameters"]
    floor_z = params["bin_floor_z_m"]
    lo, hi = bin_box()
    Tw = world_T_optical()
    load = lambda: np.array(yaml.safe_load(cfg.read_text())["ar4_pipeline"]["ros__parameters"]["roi_poly_px"],
                            float).reshape(-1, 2)
    poly, drag, mouse = load(), [None], [0, 0]
    node, bridge, info, frame = rclpy.create_node("roi_view"), CvBridge(), [None], [None]
    node.create_subscription(CameraInfo, "/camera/rgb/camera_info", lambda m: info.__setitem__(0, m), 10)
    node.create_subscription(Image, "/camera/rgb/image_raw", lambda m: frame.__setitem__(0, m), qos_profile_sensor_data)

    def on_mouse(ev, x, y, *_):
        mouse[:] = x, y
        if ev == cv2.EVENT_LBUTTONDOWN:
            d = np.linalg.norm(poly - (x, y), axis=1)
            drag[0] = int(d.argmin()) if d.min() < 12 else None
        elif ev == cv2.EVENT_MOUSEMOVE and drag[0] is not None:
            poly[drag[0]] = x, y
        elif ev == cv2.EVENT_LBUTTONUP:
            drag[0] = None

    win = "bin ROI (drag green corners, s=save r=reload q=quit)"
    cv2.namedWindow(win)
    cv2.setMouseCallback(win, on_mouse)
    while True:
        rclpy.spin_once(node, timeout_sec=0.03)
        if info[0] is None or frame[0] is None:
            continue
        K = np.array(info[0].k).reshape(3, 3)
        img = cv2.undistort(bridge.imgmsg_to_cv2(frame[0], "bgr8"), K, np.array(info[0].d), None, K)  # = pipeline

        def px(p):
            c = np.linalg.inv(Tw) @ np.r_[p, 1]
            return (K @ (c[:3] / c[2]))[:2]

        for z, col in ((floor_z, (0, 255, 255)), (RIM_Z, (0, 140, 255))):
            box = [px([x, y, z]) for x, y in ((lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1]))]
            cv2.polylines(img, [np.int32(box)], True, col, 1)
        hull = cv2.convexHull(np.float32(poly))
        cv2.polylines(img, [np.int32(hull)], True, (0, 255, 0), 2)
        for k, (u, v) in enumerate(poly):
            cv2.circle(img, (int(u), int(v)), 5, (0, 255, 0), -1)
            cv2.putText(img, str(k), (int(u) + 6, int(v) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        for row, (i, c) in enumerate(sorted(marker_corners(gray).items())):
            T = marker_pose(c, a.marker_mm / 1000, K, np.zeros(5))
            ctr = c.mean(axis=0)
            in_roi = cv2.pointPolygonTest(hull, tuple(map(float, ctr)), False) >= 0
            ok = in_roi and T is not None
            cv2.polylines(img, [np.int32(c)], True, (255, 255, 0) if ok else (0, 0, 255), 2)
            cv2.putText(img, str(i), tuple(np.int32(ctr)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
            if T is not None:
                p = (Tw @ T)[:3, 3]
                in_crop = bool(np.all(p[:2] >= lo[:2]) and np.all(p[:2] <= hi[:2]))
                txt = (f"{i}: ({p[0]:+.3f},{p[1]:+.3f},{p[2]:+.3f}) px ({ctr[0]:.0f},{ctr[1]:.0f}) "
                       f"roi {'in' if in_roi else 'OUT'} crop {'in' if in_crop else 'OUT'}")
                cv2.putText(img, txt, (5, 15 + 15 * row), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
        cv2.putText(img, f"cursor ({mouse[0]}, {mouse[1]})", (5, img.shape[0] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                    (255, 255, 255), 1)
        cv2.imshow(win, img)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord("r"):
            poly = load()
        if key == ord("s"):
            nums = ", ".join(str(int(round(v))) for v in poly.ravel())
            txt, n = re.subn(r"^(\s*roi_poly_px:\s*)\[[^\]]*\]", rf"\g<1>[{nums}]", cfg.read_text(), count=1, flags=re.M)
            assert n == 1, "roi_poly_px line not found"
            cfg.write_text(txt)
            print(f"saved roi_poly_px: [{nums}] -> {cfg} (restart pipeline.launch.py to use it)")
    cv2.destroyAllWindows()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ids", type=int, nargs="+", default=[30, 31, 32, 33])
    ap.add_argument("--marker-mm", type=float, default=46.0, help="black edge (printed at 92 %%, 2026-11-25)")
    ap.add_argument("--height-mm", type=float, default=80.0, help="flange face above the marker centre")
    ap.add_argument("--approach-mm", type=float, default=100.0, help="start of the straight descent (>= rim + 100)")
    ap.add_argument("--frames", type=int, default=15)
    ap.add_argument("--speed", type=float, default=0.1, help="velocity/acceleration scaling")
    ap.add_argument("--plan-only", action="store_true", help="detect, IK and plan; never move the robot")
    ap.add_argument("--roi", action="store_true", help="live bin-ROI view with the markers (no robot)")
    a = ap.parse_args()
    assert 0 < a.speed <= 0.3 and a.height_mm >= 10, "speed <= 0.3 and height >= 10 mm"
    rclpy.init()
    try:
        roi_view(a) if a.roi else Touch(a).run()
    except KeyboardInterrupt:
        print("\nstopped")
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
