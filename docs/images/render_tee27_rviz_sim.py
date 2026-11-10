# SIMULATED synthetic data (not camera data) for pipeline testing: tee Ø27/OD33 (1_ongnhuaT.STL, mm)
# on white Forex, structured-light (Astra-like) error model, then ROI → voxel → SOR → plane removal.
# Usage: python3 render_tee27_rviz_sim.py TEE.STL OUT_DIR IMG_PREFIX
#   writes OUT_DIR/{raw,preprocessed,tee}.ply (camera_depth_optical_frame, m) and IMG_PREFIX{,_removed}.png
import sys, os, struct, numpy as np, matplotlib
from scipy import ndimage
from scipy.spatial import cKDTree
matplotlib.use('Agg'); import matplotlib.pyplot as plt
rng = np.random.default_rng(11)
fx = fy = 570.0; cx0, cy0 = 320.0, 240.0; W, H = 640, 480   # Astra Pro depth intrinsics (approx.)
B = 0.075                                                    # IR projector–camera baseline [m]
z_floor, thr = 0.697, 0.008
tx, ty, yaw = 0.0, 0.06, np.radians(-10)
ROI_MIN, ROI_MAX = np.array([-0.11, -0.14, 0.55]), np.array([0.19, 0.16, 0.72])  # = preprocessing.yaml

def field(sig):                                              # smooth random field, unit std, flattened
    f = ndimage.gaussian_filter(rng.normal(size=(H, W)), sig, mode='wrap'); return ((f - f.mean()) / f.std()).ravel()

# ---- scene: STL surface samples posed on the floor -------------------------------------------------
b = open(sys.argv[1], 'rb').read(); n = struct.unpack('<I', b[80:84])[0]
T = np.frombuffer(b[84:], np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]), count=n)['v'].astype(float)
nrm = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]); area = np.linalg.norm(nrm, axis=1) / 2
nrm /= np.linalg.norm(nrm, axis=1, keepdims=True)
idx = np.repeat(np.arange(n), rng.poisson(area / 0.04)); r1, r2 = rng.random((2, idx.size)); s = np.sqrt(r1)
S = (1 - s)[:, None] * T[idx, 0] + (s * (1 - r2))[:, None] * T[idx, 1] + (s * r2)[:, None] * T[idx, 2]; N = nrm[idx]
a, c, h = (S[:, 1] - 52) / 1000, (S[:, 2] - 16.5) / 1000, S[:, 0] / 1000   # run ∥ Y, branch ∥ +Z, x = height
cs, sn = np.cos(yaw), np.sin(yaw)
floor = lambda x, y: z_floor + 0.025 * x - 0.012 * y - 0.003 * (1 - ((x - 0.04)**2 + (y - 0.01)**2) / 0.03)
X = tx + a * cs - c * sn; Y = ty + a * sn + c * cs; Z = floor(X, Y) - h
Nc = np.c_[N[:, 1] * cs - N[:, 2] * sn, N[:, 1] * sn + N[:, 2] * cs, -N[:, 0]]
ray = np.c_[X, Y, Z] / np.linalg.norm(np.c_[X, Y, Z], axis=1, keepdims=True)
f = np.einsum('ij,ij->i', Nc, ray) < 0
X, Y, Z, Nc, ray = X[f], Y[f], Z[f], Nc[f], ray[f]

def zbuf(px, py, z):
    u, v = np.round(px).astype(int), np.round(py).astype(int); ok = (u >= 0) & (u < W) & (v >= 0) & (v < H)
    pix = v[ok] * W + u[ok]; buf = np.full(W * H, np.inf); np.minimum.at(buf, pix, z[ok]); return buf, ok, pix

zb, ok, pix = zbuf(fx * X / Z + cx0, fy * Y / Z + cy0, Z)
near = Z[ok] <= zb[pix] + 1e-9; win = np.flatnonzero(ok)[near]; _, first = np.unique(pix[near], return_index=True); win = win[first]
uu, vv = np.meshgrid(np.arange(W), np.arange(H)); u_, v_ = uu.ravel(), vv.ravel()
dx, dy = (u_ - cx0) / fx, (v_ - cy0) / fy
zf = np.full(W * H, z_floor)
for _ in range(3): zf = floor(dx * zf, dy * zf)
depth, cosn, tee = zf.copy(), np.ones(W * H), np.zeros(W * H, bool)
tp = np.round(fy * Y[win] / Z[win] + cy0).astype(int) * W + np.round(fx * X[win] / Z[win] + cx0).astype(int)
depth[tp], cosn[tp], tee[tp] = Z[win], -np.einsum('ij,ij->i', Nc[win], ray[win]), True

pb, _, _ = zbuf(fx * (X - B) / Z + cx0, fy * Y / Z + cy0, Z)          # projector shadow
pu = np.round(fx * (dx * depth - B) / depth + cx0).astype(int); inb = (pu >= 0) & (pu < W)
shadow = np.zeros(W * H, bool); shadow[inb] = pb[v_[inb] * W + pu[inb]] < depth[inb] - 0.003

# ---- structured-light error model, in disparity space ----------------------------------------------
disp = fx * B / depth                                                   # ~61 px at 0.7 m
zi = depth.reshape(H, W)
edge = (ndimage.maximum_filter(zi, 5) - ndimage.minimum_filter(zi, 5) > 0.012).ravel()
sm = ndimage.uniform_filter(disp.reshape(H, W), 5).ravel()             # block-matching window smoothing
disp = np.where(edge, disp, sm)
disp += 0.05 * field(3) + 0.03 * rng.normal(size=W * H) + 0.12 * (1 - cosn) * tee * rng.normal(size=W * H)
fg = ndimage.maximum_filter(disp.reshape(H, W), 5).ravel()             # foreground disparity near edges
r = rng.random(W * H)
disp = np.where(edge & (r < 0.35), fg, disp)                            # edge fattening
fly = edge & (r >= 0.35) & (r < 0.55)
disp[fly] += rng.random(fly.sum()) * (fg[fly] - disp[fly])              # flying pixels between fg and bg
disp = np.round(disp * 8) / 8                                           # 1/8 px sub-pixel quantization
valid = ~shadow & ~(edge & (r >= 0.55) & (r < 0.85))                    # dropouts along discontinuities
hot = np.exp(-(((dx * depth - 0.05)**2 + (dy * depth)**2) / (2 * 0.05**2)))
valid &= ~(~tee & (field(4) + 2.0 * hot > 2.2))                         # saturated white Forex under camera
valid &= ~(field(1.5) > 2.6)                                            # scattered low-SNR speckle holes
valid &= ~(tee & (cosn > 0.985) & (field(2) > 0.0))                     # glossy uPVC highlight, irregular
valid &= ~(tee & (cosn < 0.35))                                         # grazing incidence
valid = ndimage.binary_opening(valid.reshape(H, W), np.ones((2, 2))).ravel()  # matcher rejects isolated px
z = fx * B / disp
raw = np.c_[dx * z, dy * z, z][valid]

# ---- same preprocessing as ar4_perception: ROI → voxel 3 mm → SOR(k=20, 2.0σ) -----------------------
R = raw[np.all((raw > ROI_MIN) & (raw < ROI_MAX), axis=1)]
_, inv = np.unique(np.floor(R / 0.003).astype(np.int64), axis=0, return_inverse=True); inv = inv.ravel()
P = np.zeros((inv.max() + 1, 3)); np.add.at(P, inv, R); P /= np.bincount(inv)[:, None]
md = cKDTree(P).query(P, 21)[0][:, 1:].mean(1); P = P[md <= md.mean() + 2.0 * md.std()]

best, bestn = None, 0                                                   # RANSAC: normal ≈ camera z, near floor
for _ in range(300):
    p0, p1, p2 = P[rng.choice(len(P), 3, replace=False)]
    nn = np.cross(p1 - p0, p2 - p0); L = np.linalg.norm(nn)
    if L < 1e-9: continue
    nn = nn / L * np.sign(nn[2])
    if nn[2] < np.cos(np.radians(12)) or abs(p0[2] - z_floor) > 0.03: continue
    cnt = np.sum(np.abs((P - p0) @ nn) < thr)
    if cnt > bestn: best, bestn = (p0, nn), cnt
p0, nn = best; inl = np.abs((P - p0) @ nn) < thr
A = np.c_[P[:, :2], np.ones(len(P))]; coef = np.linalg.lstsq(A[inl], P[inl, 2], rcond=None)[0]
obj = P[(A @ coef) - P[:, 2] > thr]
assert len(obj) > 50 and inl.sum() > 0.8 * len(P), (len(obj), inl.sum(), len(P))

os.makedirs(sys.argv[2], exist_ok=True)
for name, p in (('raw', raw), ('preprocessed', P), ('tee', obj)):
    with open(os.path.join(sys.argv[2], name + '.ply'), 'wb') as fo:
        fo.write((f'ply\nformat binary_little_endian 1.0\ncomment SIMULATED (not camera data) tee27 on Forex, '
                  f'frame camera_depth_optical_frame, metres\nelement vertex {len(p)}\n'
                  'property float x\nproperty float y\nproperty float z\nend_header\n').encode())
        fo.write(p.astype('<f4').tobytes())

# ---- RViz-like orbit view ---------------------------------------------------------------------------
gc = np.array([(ROI_MIN[0] + ROI_MAX[0]) / 2, -(ROI_MIN[1] + ROI_MAX[1]) / 2, 0.0])
pitch, az, dist, foc = np.radians(58), np.radians(-4), 0.95, 900.0
eye = gc + dist * np.array([np.cos(pitch) * np.sin(az), -np.cos(pitch) * np.cos(az), np.sin(pitch)])
fwd = (gc - eye) / np.linalg.norm(gc - eye); rgt = np.cross(fwd, [0, 0, 1.0]); rgt /= np.linalg.norm(rgt); up = np.cross(rgt, fwd)
def proj(w):
    d = w - eye; zc = d @ fwd; return np.c_[foc * (d @ rgt) / zc, foc * (d @ up) / zc], zc
bg = (48 / 255,) * 3
for p, out in ((P, sys.argv[3] + '.png'), (obj, sys.argv[3] + '_removed.png')):
    fig = plt.figure(figsize=(10.9, 8.7), facecolor=bg); ax = fig.add_axes([0, 0, 1, 1]); ax.set_facecolor(bg); ax.axis('off')
    for g in np.linspace(-0.25, 0.25, 11):                              # 10×10 grid, 5 cm cells
        for seg in (np.array([[g, -0.25, 0], [g, 0.25, 0]]), np.array([[-0.25, g, 0], [0.25, g, 0]])):
            q, _ = proj(seg + gc * [1, 1, 0]); ax.plot(q[:, 0], q[:, 1], color='#a0a0a0', lw=0.7, zorder=0)
    q, zc = proj(np.c_[p[:, 0], -p[:, 1], z_floor - p[:, 2]]); o = np.argsort(-zc)
    ax.scatter(q[o, 0], q[o, 1], c=p[o, 2], cmap='gist_rainbow', vmin=p[:, 2].min(), vmax=p[:, 2].max(),
               s=(0.0035 * foc / zc[o] * 0.72)**2, marker='s', linewidths=0, zorder=1)
    ax.text(470, -370, 'SIMULATED', color='#6a6a6a', fontsize=8, ha='right', va='bottom')
    ax.set_xlim(-480, 480); ax.set_ylim(-380, 380); ax.set_aspect('equal')
    fig.savefig(out, dpi=100, facecolor=bg); plt.close(fig)
print(len(raw), len(P), len(obj))
