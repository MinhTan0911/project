#!/usr/bin/env python3
"""Build the textured 3D box model from the face templates + models/<obj>/box_model.yaml.

Writes box.obj + box.mtl next to the templates (one material per face, the template PNG is its texture)
and renders a few views (--render DIR) to check the face layout against the real box.
template_to_box() maps a template pixel to box mm; the PnP detector will use it for SIFT keypoints.

    python3 scripts/build_box_model.py [--model models/milk] [--render docs/images/box_model]
"""
import argparse
from pathlib import Path

import cv2
import numpy as np
import yaml


def load(model_dir):
    """Returns {face: (tl, tr, bl) as float arrays in mm}, size_mm and {face: template image}."""
    cfg = yaml.safe_load((model_dir / "box_model.yaml").read_text())
    size = np.float64(cfg["size_mm"])
    faces, images = {}, {}
    for name, f in cfg["faces"].items():
        tl, tr, bl = (np.float64(f[k]) for k in ("tl", "tr", "bl"))
        faces[name] = (tl, tr, bl)
        images[name] = cv2.imread(str(model_dir / f"{name}.png"))
        if images[name] is None:
            raise SystemExit(f"cannot read {model_dir / name}.png")
    check(faces, size, images)
    return faces, size, images


def check(faces, size, images):
    """Each face lies on the box surface, has square corners, faces outward, and fits its template aspect."""
    half = size / 2
    for name, (tl, tr, bl) in faces.items():
        u, v = tr - tl, bl - tl
        for p in (tl, tr, bl, tl + u + v):
            assert np.all(np.abs(p) <= half + 1e-6), f"{name}: corner {p} outside the box"
        assert abs(u @ v) < 1e-6, f"{name}: corners not square"
        n = np.cross(u, v)
        centre = tl + (u + v) / 2
        axis = np.argmax(np.abs(n))
        assert abs(abs(centre[axis]) - half[axis]) < 1e-6 and n[axis] * centre[axis] > 0, \
            f"{name}: not an outward box face (template seen mirrored?)"
        h, w = images[name].shape[:2]
        ratio = (np.linalg.norm(u) / np.linalg.norm(v)) / (w / h)
        # Templates are cropped a few mm inside the edges, so allow 15 %.
        assert 0.85 < ratio < 1.15, f"{name}: box face aspect differs from the template by {ratio:.2f}"
    normals = {tuple(np.sign(np.cross(tr - tl, bl - tl)).astype(int)) for tl, tr, bl in faces.values()}
    assert len(normals) == len(faces), "two templates on the same box face"


def template_to_box(face, uv, faces, images):
    """Template pixels (N x 2, u right / v down) -> box points (N x 3, mm)."""
    tl, tr, bl = faces[face]
    h, w = images[face].shape[:2]
    uv = np.atleast_2d(np.float64(uv))
    return tl + np.outer(uv[:, 0] / w, tr - tl) + np.outer(uv[:, 1] / h, bl - tl)


def write_obj(model_dir, faces, images):
    obj, mtl = ["mtllib box.mtl"], []
    for i, (name, (tl, tr, bl)) in enumerate(faces.items()):
        br = tr + bl - tl
        obj += [f"v {p[0]:.3f} {p[1]:.3f} {p[2]:.3f}" for p in (tl, tr, br, bl)]
        obj += ["vt 0 1", "vt 1 1", "vt 1 0", "vt 0 0"]  # OBJ texture v points up
        k = 4 * i
        # tl -> tr -> br -> bl is counter-clockwise seen from outside (check() enforces u x v outward).
        obj += [f"usemtl {name}", f"f {k + 1}/{k + 1} {k + 2}/{k + 2} {k + 3}/{k + 3} {k + 4}/{k + 4}"]
        mtl += [f"newmtl {name}", "Kd 1 1 1", f"map_Kd {name}.png", ""]
    (model_dir / "box.obj").write_text("\n".join(obj) + "\n")
    (model_dir / "box.mtl").write_text("\n".join(mtl))


def render(faces, images, rvec, size_px=600, dist_mm=300.0):
    """Painter's-algorithm view of the textured box (camera at dist_mm, looking at the box centre)."""
    R = cv2.Rodrigues(np.float64(rvec))[0]
    t = np.float64([0, 0, dist_mm])
    K = np.float64([[1200, 0, size_px / 2], [0, 1200, size_px / 2], [0, 0, 1]])
    img = np.full((size_px, size_px, 3), 255, np.uint8)
    drawn = []
    for name, (tl, tr, bl) in faces.items():
        corners = np.float64([tl, tr, tr + bl - tl, bl]) @ R.T + t
        n = np.cross(corners[1] - corners[0], corners[3] - corners[0])
        if n @ corners.mean(0) >= 0:  # back face
            continue
        drawn.append((corners[:, 2].mean(), name, corners))
    for _, name, corners in sorted(drawn, reverse=True):
        px = (corners @ K.T)[:, :2] / corners[:, 2:]
        tex = images[name]
        h, w = tex.shape[:2]
        H = cv2.getPerspectiveTransform(np.float32([[0, 0], [w, 0], [w, h], [0, h]]), np.float32(px))
        warped = cv2.warpPerspective(tex, H, (size_px, size_px))
        mask = cv2.warpPerspective(np.full((h, w), 255, np.uint8), H, (size_px, size_px))
        img[mask > 0] = warped[mask > 0]
        cv2.polylines(img, [np.int32(px)], True, (0, 0, 0), 1)
        c = px.mean(0).astype(int)
        cv2.putText(img, name, tuple(c), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 3)
        cv2.putText(img, name, tuple(c), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
    return img


def main():
    root = Path(__file__).resolve().parent.parent
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", type=Path, default=root / "models" / "milk")
    ap.add_argument("--render", type=Path, help="directory for preview renders")
    args = ap.parse_args()
    faces, size, images = load(args.model)

    # Self-check of the pixel -> mm map: template corners land on the face corners.
    for name, (tl, tr, bl) in faces.items():
        h, w = images[name].shape[:2]
        got = template_to_box(name, [[0, 0], [w, 0], [0, h]], faces, images)
        assert np.allclose(got, [tl, tr, bl]), name

    write_obj(args.model, faces, images)
    print(f"wrote {args.model / 'box.obj'} + box.mtl, size {size.tolist()} mm, faces {list(faces)}")
    if args.render:
        args.render.mkdir(parents=True, exist_ok=True)
        # Four corner views (rotation vectors), each shows three faces; labels are drawn on the faces.
        views = [[0.5, 0.6, 0.0], [-0.5, -0.6, 0.0], [-0.5, np.pi - 0.6, 0.0], [0.5, np.pi + 0.6, 0.0]]
        tiles = [render(faces, images, r) for r in views]
        out = args.render / "box_model_views.png"
        cv2.imwrite(str(out), np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])]))
        print(f"wrote {out}")


if __name__ == "__main__":
    main()
