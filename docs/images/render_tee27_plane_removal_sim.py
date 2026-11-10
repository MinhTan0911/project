# SIMULATED illustration (not camera data): 1_ongnhuaT.STL (tee Ø27, OD 33, mm) lying on white Forex,
# ray-cast by a pinhole Astra-like camera, then floor removed. RViz-like look (dark bg, rainbow by z).
# Usage: python3 render_tee27_plane_removal_sim.py /home/tan/Downloads/1_ongnhuaT.STL out.png
import sys, struct, numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
rng = np.random.default_rng(3)
fx = fy = 570.0; cx0, cy0 = 320.0, 240.0; W, H = 640, 480   # Astra Pro depth intrinsics (approx.)
z_floor, thr, B = 0.697, 0.008, 0.075                        # floor depth, plane threshold, projector baseline
tx, ty, yaw = 0.04, 0.01, np.radians(-35)                    # tee pose on the floor

b = open(sys.argv[1], 'rb').read(); n = struct.unpack('<I', b[80:84])[0]
T = np.frombuffer(b[84:], np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]), count=n)['v'].astype(float)
nrm = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]); area = np.linalg.norm(nrm, axis=1) / 2
nrm /= np.linalg.norm(nrm, axis=1, keepdims=True)
k = rng.poisson(area / 0.04)                                 # ~0.2 mm sample spacing on the mesh
idx = np.repeat(np.arange(n), k); r1, r2 = rng.random((2, idx.size)); s = np.sqrt(r1)
S = (1 - s)[:, None] * T[idx, 0] + (s * (1 - r2))[:, None] * T[idx, 1] + (s * r2)[:, None] * T[idx, 2]
N = nrm[idx]
# model: run along Y (centre 52), branch along +Z (run axis at z 16.5), x = 0..33 → height above floor
a, c, h = (S[:, 1] - 52) / 1000, (S[:, 2] - 16.5) / 1000, S[:, 0] / 1000
cs, sn = np.cos(yaw), np.sin(yaw)
floor = lambda x, y: z_floor + 0.010 * x - 0.006 * y - 0.003 * (1 - ((x - 0.04)**2 + (y - 0.01)**2) / 0.03)
X = tx + a * cs - c * sn; Y = ty + a * sn + c * cs; Z = floor(X, Y) - h
Nc = np.c_[N[:, 1] * cs - N[:, 2] * sn, N[:, 1] * sn + N[:, 2] * cs, -N[:, 0]]
ray = np.c_[X, Y, Z] / np.linalg.norm(np.c_[X, Y, Z], axis=1, keepdims=True)
front = np.einsum('ij,ij->i', Nc, ray) < 0
X, Y, Z, Nc, ray = X[front], Y[front], Z[front], Nc[front], ray[front]

def zbuf(px, py, z, w=W, hgt=H):
    u, v = np.round(px).astype(int), np.round(py).astype(int); ok = (u >= 0) & (u < w) & (v >= 0) & (v < hgt)
    pix = v[ok] * w + u[ok]; buf = np.full(w * hgt, np.inf); np.minimum.at(buf, pix, z[ok]); return buf, ok, pix

zb, ok, pix = zbuf(fx * X / Z + cx0, fy * Y / Z + cy0, Z)
win = np.flatnonzero(ok)[Z[ok] <= zb[pix] + 1e-9]                  # nearest tee sample per pixel
_, first = np.unique(pix[Z[ok] <= zb[pix] + 1e-9], return_index=True); win = win[first]
cosv = -np.einsum('ij,ij->i', Nc[win], ray[win])
# full depth image: tee where hit, otherwise floor (two fixed-point steps for the tilted plane)
uu, vv = np.meshgrid(np.arange(W), np.arange(H)); dx, dy = ((uu - cx0) / fx).ravel(), ((vv - cy0) / fy).ravel()
zf = np.full(W * H, z_floor)
for _ in range(3): zf = floor(dx * zf, dy * zf)
depth, cosn, is_tee = zf.copy(), np.ones(W * H), np.zeros(W * H, bool)
tp = np.round(fy * Y[win] / Z[win] + cy0).astype(int) * W + np.round(fx * X[win] / Z[win] + cx0).astype(int)
depth[tp], cosn[tp], is_tee[tp] = Z[win], cosv, True

# projector shadow: a pixel is dark if the tee blocks the line from the projector (offset +B along x)
P3 = np.c_[dx * depth, dy * depth, depth]
pb, _, _ = zbuf(fx * (X - B) / Z + cx0, fy * Y / Z + cy0, Z)
pu = np.round(fx * (P3[:, 0] - B) / depth + cx0).astype(int); pv = np.round(fy * P3[:, 1] / depth + cy0).astype(int)
inb = (pu >= 0) & (pu < W) & (pv >= 0) & (pv < H)
shadow = np.zeros(W * H, bool); shadow[inb] = pb[pv[inb] * W + pu[inb]] < depth[inb] - 0.003

keep = ~shadow
keep &= ~(is_tee & (cosn < 0.45))                                    # grazing sides
keep &= ~(is_tee & (cosn > 0.97) & (rng.random(W * H) < 0.95))       # glossy uPVC crown
keep &= ~(is_tee & (rng.random(W * H) < 0.12))                       # sparse speckle loss on plastic
for bu, bv in rng.uniform([220, 140], [480, 360], (70, 2)):          # dropout blobs (px)
    keep &= ~((uu.ravel() - bu)**2 + (vv.ravel() - bv)**2 < rng.uniform(1, 4)**2)
z = depth + rng.normal(0, 0.0012 + 0.003 * (1 - cosn) * is_tee, W * H)
z = np.round(z / 0.002) * 0.002                                      # disparity quantization at ~0.7 m
# contact-line bumps: floor pixels next to the tee get pulled up a few mm
tee_img = is_tee.reshape(H, W); ring = np.zeros_like(tee_img)
for du, dv in ((-3, 0), (3, 0), (0, -3), (0, 3)): ring |= np.roll(np.roll(tee_img, du, 1), dv, 0)
ring = (ring & ~tee_img).ravel() & (rng.random(W * H) < 0.3)
z[ring] -= rng.uniform(0.004, 0.012, ring.sum())
P = np.c_[dx * z, dy * z, z][keep]
P = P[(P[:, 0] > -0.11) & (P[:, 0] < 0.19) & (P[:, 1] > -0.14) & (P[:, 1] < 0.16) & (P[:, 2] > 0.55) & (P[:, 2] < 0.72)]

def voxel(p, leaf=0.003):
    k = np.floor(p / leaf).astype(np.int64); _, inv = np.unique(k, axis=0, return_inverse=True)
    out = np.zeros((inv.max() + 1, 3)); np.add.at(out, inv.ravel(), p); return out / np.bincount(inv.ravel())[:, None]
P = voxel(P)

best, bestn = None, 0                                                 # RANSAC: normal ≈ camera z, near measured floor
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

bg = (48 / 255,) * 3
fig, ax = plt.subplots(1, 2, figsize=(14, 6.4), facecolor=bg)
for a_, p, t in ((ax[0], P, f'ROI → voxel 3 mm ({len(P)} pts)'),
                 (ax[1], obj, f'after plane removal, h > {thr*1000:.0f} mm ({len(obj)} pts)')):
    a_.set_facecolor(bg); a_.set_aspect('equal'); a_.axis('off')
    for g in np.arange(-0.15, 0.2001, 0.05):                          # RViz-like 5 cm grid
        a_.plot([g, g], [-0.15, 0.2], color='#a0a0a0', lw=0.5, alpha=0.5, zorder=0)
        a_.plot([-0.15, 0.2], [g, g], color='#a0a0a0', lw=0.5, alpha=0.5, zorder=0)
    a_.scatter(p[:, 0], p[:, 1], c=p[:, 2], cmap='gist_rainbow', s=9, marker='s',
               linewidths=0, vmin=p[:, 2].min(), vmax=p[:, 2].max(), zorder=1)   # RViz autocompute range
    a_.plot([-0.11, -0.11 + 0.08], [-0.14, -0.14], color='#ff2020', lw=2.5, zorder=2)  # x axis
    a_.plot([-0.11, -0.11], [-0.14, -0.14 + 0.08], color='#20ff20', lw=2.5, zorder=2)  # y axis
    a_.set_xlim(-0.15, 0.2); a_.set_ylim(0.2, -0.15); a_.set_title(t, color='#e0e0e0')
fig.suptitle('SIMULATED (not camera data) — 1_ongnhuaT.STL (Ø27, OD 33) on white Forex, colour = z (RViz rainbow)',
             color='#e0e0e0')
fig.savefig(sys.argv[2], dpi=150, facecolor=bg, bbox_inches='tight'); print(sys.argv[2], len(P), len(obj))
