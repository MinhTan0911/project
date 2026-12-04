#!/usr/bin/env python3
"""replay_prep.py REC OUT [--config pipeline.yaml] [--camera-world camera_world.yaml] [--frames 5]

REC: a recording (color.png raw colour, depth.npy = N raw depth frames uint16 mm, info.json with live K/D; without
it K/D come from data/calib/astra_color_640x480.yaml).
OUT: color.png + depth_w<k>.png (pipeline_node's median of --frames consecutive frames, one per window) +
replay.json (node parameters + T_crop = world <- camera_color_optical_frame) for ar4_replay."""
import argparse, json, shutil
from pathlib import Path
import cv2, numpy as np, yaml
from scipy.spatial.transform import Rotation

ROOT = Path('/home/tan/f_project')
LINK_TO_OPTICAL = [-0.5, 0.5, -0.5, 0.5]  # xyzw, camera_link -> camera_color_optical_frame (Astra driver, tf2_echo 2026-12-04, t = 0)


def median_depth(f):
    """pipeline_node medianDepth: per pixel median of the non-zero values (upper median), 0 if valid in <= half."""
    n = len(f)
    valid = f > 0
    s = np.sort(np.where(valid, f, np.iinfo(np.uint16).max), axis=0)  # valid values first
    c = valid.sum(0)
    m = np.take_along_axis(s, (c // 2)[None], 0)[0]
    m[c * 2 <= n] = 0
    return m.astype(np.uint16)


def tf(xyz, xyzw):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(xyzw).as_matrix()
    T[:3, 3] = xyz
    return T


def main():
    a = argparse.ArgumentParser()
    a.add_argument('rec')
    a.add_argument('out')
    a.add_argument('--config', default=str(ROOT / 'src/ar4_perception/config/pipeline.yaml'))
    a.add_argument('--camera-world', default=str(ROOT / 'data/calib/camera_world.yaml'))
    a.add_argument('--frames', type=int, default=5)
    o = a.parse_args()
    rec, out = Path(o.rec), Path(o.out)
    out.mkdir(parents=True, exist_ok=True)
    p = yaml.safe_load(open(o.config))['ar4_pipeline']['ros__parameters']
    if (rec / 'info.json').exists():
        info = json.load(open(rec / 'info.json'))
    else:  # older recordings: the calibrated colour intrinsics the driver publishes
        c = yaml.safe_load(open(ROOT / 'data/calib/astra_color_640x480.yaml'))
        info = {'K': c['camera_matrix']['data'], 'D': c['distortion_coefficients']['data']}
    cw = yaml.safe_load(open(o.camera_world))
    assert cw['parent'] == 'world' and cw['child'] == 'camera_link', cw
    T = tf(cw['xyz'], cw['xyzw']) @ tf([0, 0, 0], LINK_TO_OPTICAL)
    d = np.load(rec / 'depth.npy')
    assert d.dtype == np.uint16 and d.ndim == 3, (d.dtype, d.shape)
    for k in range(len(d) // o.frames):
        cv2.imwrite(str(out / f'depth_w{k}.png'), median_depth(d[k * o.frames:(k + 1) * o.frames]))
    if rec.resolve() != out.resolve():
        shutil.copy(rec / 'color.png', out / 'color.png')
    keys = ['ratio', 'min_inliers', 'ransac_px', 'clahe_clip', 'upscale', 'bg_threshold', 'bg_dilate_px', 'shadow_min_ratio',
            'shadow_max_ratio', 'shadow_max_ab', 'min_area_px', 'max_objects', 'faces', 'face_min_inliers', 'roi_poly_px',
            'z_range_m', 'depth_shift_px', 'depth_correction', 'bin_floor_z_m', 'suction_diameter_m']
    bc = p['bin_crop_m']
    r = {k: p[k] for k in keys}
    r.update(K=info['K'], D=info['D'], T_crop=T.flatten().tolist(), crop_lo=bc[:3], crop_hi=bc[3:],
             template_dir=str(ROOT / 'models/milk'), source=str(rec.resolve()), config=o.config, camera_world=o.camera_world)
    json.dump(r, open(out / 'replay.json', 'w'), indent=1)
    print(f'{out}: {len(d) // o.frames} windows of {o.frames} frames')


if __name__ == '__main__':
    # self-check of the median against the node rule on one pixel stack
    f = np.array([[[0]], [[900]], [[905]], [[0]], [[910]]], np.uint16)
    assert median_depth(f)[0, 0] == 905 and median_depth(f[:4])[0, 0] == 0
    main()
