#!/usr/bin/env python3
"""Capture SIFT templates for the six faces of a box (default: Vinamilk, models/milk) from the Astra color stream.

Run the camera first:  scripts/start_camera.sh color_width:=1280 color_height:=720
Then:                  python3 scripts/capture_template.py [--out models/milk]

Live window keys: 1-6 capture a face (see FACES), b saves the whole frame of the EMPTY bin
(--bg, for background subtraction in sift_detector_node), q quits. After a capture, drag a
rectangle a few mm INSIDE the face edges (keeps background out of the descriptors),
Enter saves, c cancels. --image FILE uses a still image instead of the camera.
"""
import argparse
from pathlib import Path

import cv2

# front/back = the two large faces; long_* = the two long narrow sides; end_* = the two small ends.
FACES = ["front", "back", "long_a", "long_b", "end_a", "end_b"]


def save_face(frame, roi, out_dir, name):
    """Crop roi=(x, y, w, h) from a BGR frame, save it as <name>.png, return SIFT keypoint count."""
    x, y, w, h = roi
    crop = frame[y:y + h, x:x + w]
    if crop.size == 0:
        raise ValueError(f"empty ROI {roi}")
    out_dir.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_dir / f"{name}.png"), crop)
    return len(cv2.SIFT_create().detect(cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY), None))


def capture(frame, out_dir, name):
    roi = cv2.selectROI(f"select {name}", frame, showCrosshair=False)
    cv2.destroyWindow(f"select {name}")
    if roi[2] == 0 or roi[3] == 0:
        print(f"{name}: cancelled")
        return
    n = save_face(frame, roi, out_dir, name)
    # ~150 is a rough guess for a usable template, not a measured threshold.
    print(f"{name}: saved {roi[2]}x{roi[3]} px, {n} SIFT keypoints" + ("  (few: move closer)" if n < 150 else ""))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=Path(__file__).resolve().parent.parent / "models" / "milk")
    ap.add_argument("--bg", type=Path, default=Path(__file__).resolve().parent.parent / "data" / "sift_background.png")
    ap.add_argument("--topic", default="/camera/rgb/image_raw")
    ap.add_argument("--image", type=Path, help="use a still image instead of the camera")
    args = ap.parse_args()

    latest = [None]
    if args.image:
        latest[0] = cv2.imread(str(args.image))
        if latest[0] is None:
            raise SystemExit(f"cannot read {args.image}")
        spin = lambda: None
    else:
        import rclpy
        from cv_bridge import CvBridge
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        rclpy.init()
        node = rclpy.create_node("capture_template")
        bridge = CvBridge()
        node.create_subscription(Image, args.topic,
                                 lambda m: latest.__setitem__(0, bridge.imgmsg_to_cv2(m, "bgr8")),
                                 qos_profile_sensor_data)
        spin = lambda: rclpy.spin_once(node, timeout_sec=0.01)

    print("keys: " + ", ".join(f"{i + 1}={f}" for i, f in enumerate(FACES)) + ", b=empty-bin background, q=quit")
    print(f"saving to {args.out}")
    while True:
        spin()
        if latest[0] is not None:
            cv2.imshow("capture_template", latest[0])
        key = cv2.waitKey(30) & 0xFF
        if key == ord("q"):
            break
        if key == ord("b") and latest[0] is not None:
            args.bg.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(args.bg), latest[0])
            print(f"background: saved {latest[0].shape[1]}x{latest[0].shape[0]} to {args.bg}")
        if ord("1") <= key <= ord("6") and latest[0] is not None:
            capture(latest[0].copy(), args.out, FACES[key - ord("1")])
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
