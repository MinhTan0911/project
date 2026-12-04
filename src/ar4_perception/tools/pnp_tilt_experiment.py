# Experiment: can SIFT corners + solvePnP(IPPE) (+ depth plane check) recover pose of a tilted box face?
# Run: python -I ar4_perception/tools/pnp_tilt_experiment.py <repo root>  (conda env ar4)
import sys, cv2, numpy as np
rng = np.random.default_rng(0)
ROOT = sys.argv[1]
K = np.array([[1140., 0, 639.5], [0, 1140., 359.5], [0, 0, 1]])  # 1280x720 colour, approx 2x the 640x480 K
bg = cv2.resize(cv2.imread(ROOT + '/clouds/bin_2026-11-12/sample_000/color.png'), (1280, 720))
# face -> physical size (m) along template width, height: model 45(x) x 30(y) x 120(z)
FACES = {'front': (0.120, 0.045), 'long_a': (0.120, 0.030), 'end_a': (0.045, 0.030)}
sift = cv2.SIFT_create()
flann = cv2.FlannBasedMatcher({'algorithm': 1, 'trees': 5}, {'checks': 50})

def rot(axis, a):
    return cv2.Rodrigues(np.asarray(axis, float) * a)[0]

def trial(face, tilt_deg, tmpl, kt, dt):
    h, w = tmpl.shape[:2]
    W, H = FACES[face]
    if w < h: W, H = H, W                      # template orientation decides which side is width
    R = rot([0, 0, 1], rng.uniform(-np.pi, np.pi)) @ rot([np.cos(a := rng.uniform(0, np.pi)), np.sin(a), 0], np.radians(tilt_deg))
    t = np.array([rng.uniform(-.1, .1), rng.uniform(-.08, .08), rng.uniform(.70, .78)])
    obj = np.array([[-W/2, -H/2, 0], [W/2, -H/2, 0], [W/2, H/2, 0], [-W/2, H/2, 0]])   # TL TR BR BL, face centre origin
    S = np.array([[W/w, 0, -W/2], [0, H/h, -H/2], [0, 0, 1]])                          # template px -> face metres
    Hm = K @ np.column_stack([R[:, 0], R[:, 1], t]) @ S
    img = bg.copy()
    warped = cv2.warpPerspective(tmpl, Hm, (1280, 720))
    mask = cv2.warpPerspective(np.full((h, w), 255, np.uint8), Hm, (1280, 720))
    img[mask > 0] = warped[mask > 0]
    img = cv2.GaussianBlur(img, (3, 3), 0.8)
    big = cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), None, fx=2, fy=2)          # config upscale: 2
    ks, ds = sift.detectAndCompute(big, None)
    if ds is None or dt is None: return None
    good = [m for m, n in flann.knnMatch(dt, ds, k=2) if m.distance < .75 * n.distance]
    if len(good) < 10: return None
    src = np.float32([kt[m.queryIdx].pt for m in good]); dst = np.float32([ks[m.trainIdx].pt for m in good]) / 2
    Hest, inl = cv2.findHomography(src, dst, cv2.RANSAC, 4.0)
    if Hest is None or inl.sum() < 10: return None
    corners = cv2.perspectiveTransform(np.float32([[0, 0], [w, 0], [w, h], [0, h]])[None], Hest)[0]
    n, rv, tv, _ = cv2.solvePnPGeneric(obj, corners, K, None, flags=cv2.SOLVEPNP_IPPE)
    # depth: plane normal from scene points (Astra noise -> ~3 deg normal error), centre depth +-2 mm
    n_true = R[:, 2]
    n_meas = rot(np.cross(n_true, [1, 0, 0]) / np.linalg.norm(np.cross(n_true, [1, 0, 0])), np.radians(rng.normal(0, 3))) @ n_true
    sols = [(cv2.Rodrigues(r)[0], tt.ravel()) for r, tt in zip(rv, tv)]
    best = max(sols, key=lambda s: abs(s[0][:, 2] @ n_meas))           # IPPE ambiguity: pick normal matching depth
    Rb, tb = best
    tb = tb * (t[2] + rng.normal(0, .002)) / tb[2]                       # depth fixes scale along the ray
    def rerr(Ra):  # face symmetric under 180 deg in-plane flip
        return min(np.degrees(np.arccos(np.clip((np.trace(Ra.T @ R @ F) - 1) / 2, -1, 1))) for F in (np.eye(3), rot([0, 0, 1], np.pi)))
    # hybrid: plane from depth, corners = camera rays hit that plane, in-plane axis from SIFT corners
    p0 = t + rng.normal(0, .002, 3)
    rays = np.linalg.solve(K, np.column_stack([corners, np.ones(4)]).T).T
    P = np.array([r * (n_meas @ p0) / (n_meas @ r) for r in rays])
    z = n_meas if n_meas @ R[:, 2] > 0 else -n_meas   # sign: normal toward camera, known from depth
    x = (P[1] - P[0]) + (P[2] - P[3]); x -= (x @ z) * z; x /= np.linalg.norm(x)
    Rh = np.column_stack([x, np.cross(z, x), z]); th = P.mean(0)
    return rerr(Rb), np.linalg.norm(tb - t) * 1000, rerr(Rh), int(inl.sum()), np.linalg.norm(th - t) * 1000

print('face    tilt  found | PnP rot_med p90  t_med p90 | HYB rot_med p90  t_med p90 | inl')
for face in FACES:
    tmpl = cv2.imread(f'{ROOT}/models/milk_synth/{face}.png')
    kt, dt = sift.detectAndCompute(cv2.cvtColor(tmpl, cv2.COLOR_BGR2GRAY), None)
    for tilt in (0, 20, 35, 50, 60, 70):
        res = [r for r in (trial(face, tilt, tmpl, kt, dt) for _ in range(30)) if r]
        if not res: print(f'{face:7s} {tilt:4d}   0/30'); continue
        a = np.array(res)
        m = lambda c: f'{np.median(a[:,c]):5.1f} {np.percentile(a[:,c],90):5.1f}'
        print(f'{face:7s} {tilt:4d}  {len(res):2d}/30 | {m(0)}  {m(1)} | {m(2)}  {m(4)} | {np.median(a[:,3]):3.0f}')
