#!/usr/bin/env python3
"""Save one image per SIFT pipeline step (for the report), using the parameters in sift_detection.yaml.

Mirrors src/ar4_perception/src/sift_detector.cpp (background subtraction is off, as in the live setup).
Run with the camera (and optionally sift_detection.launch.py, for the real node's debug view) running:
    python3 scripts/sift_report_images.py [--out docs/images/sift_report] [--image frame.png]
"""
import argparse
from pathlib import Path

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
COLORS = [(0, 255, 0), (255, 0, 255), (255, 128, 0)]


def grab(topic, n=3):
    """Return the n-th frame from an image topic (BGR)."""
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    rclpy.init()
    node, bridge, frames = rclpy.create_node("sift_report_images"), CvBridge(), []
    node.create_subscription(Image, topic, lambda m: frames.append(bridge.imgmsg_to_cv2(m, "bgr8")),
                             qos_profile_sensor_data)
    for _ in range(100):
        if len(frames) >= n:
            break
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    return frames[-1] if frames else None


def label(img, text, org=(8, 24), color=(0, 0, 255)):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 4)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
    return img


def best_face(templates, kp, desc, cfg):
    """Same rules as SiftDetector::best_face; returns (best or None, per-template stats)."""
    flann = cv2.FlannBasedMatcher()
    best, stats = None, []
    for face, img, tk, td in templates:
        good = [m[0] for m in flann.knnMatch(td, desc, k=2) if len(m) == 2 and m[0].distance < cfg["ratio"] * m[1].distance]
        s = {"face": face, "matches": len(good), "inliers": 0, "reject": ""}
        stats.append(s)
        min_inl = dict(zip(cfg["faces"], cfg.get("face_min_inliers") or [])).get(face, cfg["min_inliers"])
        if len(good) < max(4, min_inl):
            s["reject"] = "too few ratio-test matches"
            continue
        src = np.float32([tk[m.queryIdx].pt for m in good])
        dst = np.float32([kp[m.trainIdx].pt for m in good])
        H, inl = cv2.findHomography(src, dst, cv2.RANSAC, cfg["ransac_px"])
        if H is None:
            s["reject"] = "no homography"
            continue
        s["inliers"] = int(inl.sum())
        if s["inliers"] < min_inl:
            s["reject"] = "inliers < min_inliers"
            continue
        if best and s["inliers"] <= best["inliers"]:
            s["reject"] = "fewer inliers than another face"
            continue
        h, w = img.shape[:2]
        quad = cv2.perspectiveTransform(np.float32([[0, 0], [w, 0], [w, h], [0, h]]).reshape(-1, 1, 2), H).reshape(-1, 2)
        top, left = np.linalg.norm(quad[1] - quad[0]), np.linalg.norm(quad[3] - quad[0])
        aspect = (top / left) / (w / h)
        if not cv2.isContourConvex(quad) or cv2.contourArea(quad) < cfg["min_area_px"] or not 0.5 <= aspect <= 2.0:
            s["reject"] = "bad shape (convex/area/aspect)"
            continue
        if best:
            next(x for x in stats if x["face"] == best["face"])["reject"] = "fewer inliers than another face"
        best = {"face": face, "img": img, "tk": tk, "good": good, "inl": inl.ravel().astype(bool),
                "quad": quad, "inliers": s["inliers"], "short": min(top, left)}
    return best, stats


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=ROOT / "docs" / "images" / "sift_report")
    ap.add_argument("--image", type=Path, help="use a saved full frame instead of the camera")
    ap.add_argument("--config", type=Path, default=ROOT / "src" / "ar4_perception" / "config" / "sift_detection.yaml")
    ap.add_argument("--templates", type=Path, default=ROOT / "models" / "milk")
    args = ap.parse_args()
    cfg = yaml.safe_load(args.config.read_text())["sift_detector"]["ros__parameters"]
    args.out.mkdir(parents=True, exist_ok=True)

    frame = cv2.imread(str(args.image)) if args.image else grab("/camera/rgb/image_raw")
    if frame is None:
        raise SystemExit("no frame (camera running? --image path ok?)")
    x, y, w, h = cfg["roi_px"]
    if w * h == 0:
        x, y, w, h = 0, 0, frame.shape[1], frame.shape[0]
    x, y = max(x, 0), max(y, 0)
    w, h = min(w, frame.shape[1] - x), min(h, frame.shape[0] - y)
    roi = frame[y:y + h, x:x + w]
    up = float(cfg.get("upscale", 1.0))
    clahe = cv2.createCLAHE(cfg["clahe_clip"], (8, 8)) if cfg["clahe_clip"] > 0 else None
    to_gray = lambda im: clahe.apply(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)) if clahe else cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
    lines = []

    # 1. Frame + ROI, 2. ROI crop.
    f1 = frame.copy()
    cv2.rectangle(f1, (x, y), (x + w, y + h), (0, 0, 255), 3)
    cv2.imwrite(str(args.out / "01_frame_roi.png"), label(f1, f"ROI [{x}, {y}, {w}, {h}]"))
    cv2.imwrite(str(args.out / "02_roi.png"), roi)
    cv2.imwrite(str(args.out / "00_frame_raw.png"), frame)

    # 3. Gray before / after CLAHE.
    g_raw = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    g = to_gray(roi)
    cv2.imwrite(str(args.out / "03_gray_vs_clahe.png"), np.hstack([
        label(cv2.cvtColor(g_raw, cv2.COLOR_GRAY2BGR), "gray"),
        label(cv2.cvtColor(g, cv2.COLOR_GRAY2BGR), f"CLAHE clip {cfg['clahe_clip']}")]))

    # 4. SIFT keypoints (on the upscaled ROI, mapped back), with and without upscale for comparison.
    sift = cv2.SIFT_create()
    kp1 = sift.detect(g, None)
    gu = cv2.resize(g, None, fx=up, fy=up, interpolation=cv2.INTER_CUBIC) if up > 1 else g
    kp, desc = sift.detectAndCompute(gu, None)
    for k in kp:
        k.pt = (k.pt[0] / up, k.pt[1] / up)
        k.size /= up
    kp_img = cv2.drawKeypoints(roi, kp, None, (0, 255, 255), cv2.DRAW_MATCHES_FLAGS_DRAW_RICH_KEYPOINTS)
    cv2.imwrite(str(args.out / "04_keypoints.png"), label(kp_img, f"{len(kp)} SIFT keypoints (upscale x{up:g})"))
    kp1_img = cv2.drawKeypoints(roi, kp1, None, (0, 255, 255), cv2.DRAW_MATCHES_FLAGS_DRAW_RICH_KEYPOINTS)
    cv2.imwrite(str(args.out / "04b_keypoints_no_upscale.png"), label(kp1_img, f"{len(kp1)} SIFT keypoints (no upscale)"))
    lines.append(f"scene keypoints: {len(kp)} (upscale x{up:g}), {len(kp1)} without upscale")

    templates = []
    for face in cfg["faces"]:
        img = cv2.imread(str(args.templates / f"{face}.png"))
        if face in (cfg.get("stretch_to_front") or []):  # same as SiftConfig::stretch_to_front
            fh, fw = cv2.imread(str(args.templates / "front.png")).shape[:2]
            tk, td = sift.detectAndCompute(to_gray(cv2.resize(img, (fw, fh), interpolation=cv2.INTER_CUBIC)), None)
            for k in tk:
                k.pt = (k.pt[0] * img.shape[1] / fw, k.pt[1] * img.shape[0] / fh)
        else:
            tk, td = sift.detectAndCompute(to_gray(img), None)
        templates.append((face, img, tk, td))
        lines.append(f"template {face}: {img.shape[1]}x{img.shape[0]} px, {len(tk)} keypoints")
    tpl_kp = [cv2.drawKeypoints(img, tk, None, (0, 255, 255)) for _, img, tk, _ in templates]
    width = max(t.shape[1] for t in tpl_kp)
    cv2.imwrite(str(args.out / "04c_template_keypoints.png"), np.vstack([
        label(cv2.copyMakeBorder(t, 0, 6, 0, width - t.shape[1], cv2.BORDER_CONSTANT), f"{f}: {len(tk)} kp")
        for t, (f, _, tk, _) in zip(tpl_kp, templates)]))

    # 5-6. Per object: ratio-test matches, RANSAC inliers; 7. final detections.
    final = roi.copy()
    left_kp, left_desc = list(kp), desc
    n = 0
    while n < cfg.get("max_objects", 1) and len(left_kp) >= 4:
        best, stats = best_face(templates, left_kp, left_desc, cfg)
        lines.append(f"round {n + 1}:")
        lines += [f"  {s['face']:7s} ratio-test matches {s['matches']:4d}  inliers {s['inliers']:4d}  "
                  + (s["reject"] or "ACCEPTED") for s in stats]
        if not best:
            break
        n += 1
        tag = f"{n}_{best['face']}"
        draw = dict(flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS)
        m_img = cv2.drawMatches(best["img"], best["tk"], roi, left_kp, best["good"], None, matchColor=(0, 200, 255), **draw)
        cv2.imwrite(str(args.out / f"05_ratio_matches_{tag}.png"),
                    label(m_img, f"#{n} {best['face']}: {len(best['good'])} ratio-test matches (ratio {cfg['ratio']})"))
        inl = [m for m, ok in zip(best["good"], best["inl"]) if ok]
        i_img = cv2.drawMatches(best["img"], best["tk"], roi, left_kp, inl, None, matchColor=(0, 255, 0), **draw)
        cv2.imwrite(str(args.out / f"06_ransac_inliers_{tag}.png"),
                    label(i_img, f"#{n} {best['face']}: {len(inl)} RANSAC inliers ({cfg['ransac_px']} px)", color=(0, 160, 0)))
        col = COLORS[(n - 1) % 3]
        q = best["quad"].astype(np.int32)
        cv2.polylines(final, [q], True, col, 2)
        cv2.line(final, tuple(q[0]), tuple(q[1]), (0, 0, 255), 2)
        for m in inl:
            cv2.circle(final, tuple(np.int32(left_kp[m.trainIdx].pt)), 3, col, -1)
        top = q[np.argmin(q[:, 1])]
        label(final, f"#{n} {best['face']} {best['inliers']}", (int(top[0]) - 20, max(int(top[1]) - 6, 16)), col)
        # Drop this box's keypoints (+30% of its shorter edge), as the C++ detector does.
        keep = [i for i, k in enumerate(left_kp)
                if cv2.pointPolygonTest(best["quad"].reshape(-1, 1, 2), k.pt, True) < -0.3 * best["short"]]
        left_kp, left_desc = [left_kp[i] for i in keep], left_desc[keep]
    cv2.imwrite(str(args.out / "07_detections.png"), final)
    lines.append(f"detections: {n}")

    # Real node output, if the node is running.
    if not args.image:
        dbg = grab("/perception/sift_debug", n=2)
        if dbg is not None:
            cv2.imwrite(str(args.out / "08_node_debug.png"), dbg)
        lines.append("node debug view: " + ("saved" if dbg is not None else "not received (node not running?)"))

    (args.out / "summary.txt").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(f"saved to {args.out}")


if __name__ == "__main__":
    main()
