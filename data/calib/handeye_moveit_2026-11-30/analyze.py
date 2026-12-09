"""Offline analysis of moveit2_calibration samples (eye-to-hand): solvers, per-sample residuals, joint-offset fit."""
import sys, xml.etree.ElementTree as ET, numpy as np, yaml, cv2
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R

D = '/home/tan/f_project/data/calib/handeye_moveit_2026-11-30/'
URDF = sys.argv[1]
S = yaml.safe_load(open(D + 'samples.yaml'))
Q0 = np.array(yaml.safe_load(open(D + "joint_states.yaml"))["joint_values"], float)
BE = [np.array(s['effector_wrt_world'], float).reshape(4, 4) for s in S]
CB = [np.array(s['object_wrt_sensor'], float).reshape(4, 4) for s in S]
n = len(S); Q = np.array([Q0[i % len(Q0)] for i in range(n)])  # 20..39 = replay of 0..19
print('samples', n, 'joint sets', len(Q))

# --- FK from URDF chain base_link -> ee_link
root = ET.parse(URDF).getroot()
joints = {j.find('child').get('link'): j for j in root.findall('joint')}
chain = []
link = 'ee_link'
while link != 'base_link':
    j = joints[link]; chain.append(j); link = j.find('parent').get('link')
chain.reverse()
def T_origin(j):
    o = j.find('origin'); xyz = [float(v) for v in (o.get('xyz') or '0 0 0').split()]
    rpy = [float(v) for v in (o.get('rpy') or '0 0 0').split()]
    T = np.eye(4); T[:3, :3] = R.from_euler('xyz', rpy).as_matrix(); T[:3, 3] = xyz; return T
def fk(q, d=np.zeros(6)):
    T = np.eye(4); k = 0
    for j in chain:
        T = T @ T_origin(j)
        if j.get('type') == 'revolute':
            ax = np.array([float(v) for v in j.find('axis').get('xyz').split()])
            Tj = np.eye(4); Tj[:3, :3] = R.from_rotvec(ax * (q[k] + d[k])).as_matrix(); T = T @ Tj; k += 1
    return T
err = max(np.abs(fk(Q[i]) - BE[i]).max() for i in range(n))
print(f'FK(joint_states) vs effector_wrt_world max diff {err:.2e}  (order matches if ~0)')
print('joints deg:\n', np.round(np.degrees(Q), 1))

inv = np.linalg.inv
def solve(BEs, CBs, method):
    # eye-to-hand: pass inverses of base->ee as "gripper2base" so X = base->camera... use robot-world form
    Rw, tw, Rb, tb = [], [], [], []
    for be, cb in zip(BEs, CBs):
        eb = inv(be)  # ee <- base  (world2gripper = base->ee inverse)
        Rw.append(eb[:3, :3]); tw.append(eb[:3, 3]); Rb.append(cb[:3, :3]); tb.append(cb[:3, 3])
    # calibrateRobotWorldHandEye: world2cam (cam<-world) and base2gripper (gripper<-base) ... use cam<-board as "world2cam"
    # with world = board, base = robot base, gripper = ee:  cam<-board = (cam<-base)(base<-ee)(ee<-board)
    Rbc, tbc = [], []
    for be, cb in zip(BEs, CBs):
        Rbc.append(cb[:3, :3]); tbc.append(cb[:3, 3])
    Rg, tg = [], []
    for be in BEs:
        eb = inv(be); Rg.append(eb[:3, :3]); tg.append(eb[:3, 3])
    return Rbc, tbc, Rg, tg

# Direct AX = XB-free formulation: least squares on  base<-cam (X) and ee<-board (Y):  BE_i @ Y = X @ CB_i
def resid(p, d=None, use=None):
    X = np.eye(4); X[:3, :3] = R.from_rotvec(p[0:3]).as_matrix(); X[:3, 3] = p[3:6]
    Y = np.eye(4); Y[:3, :3] = R.from_rotvec(p[6:9]).as_matrix(); Y[:3, 3] = p[9:12]
    r = []
    for i in (use if use is not None else range(n)):
        be = BE[i] if d is None else fk(Q[i], d)
        A = be @ Y; B = X @ CB[i]
        r.extend(A[:3, 3] - B[:3, 3])                       # m
        r.extend(0.1 * R.from_matrix(B[:3, :3].T @ A[:3, :3]).as_rotvec())  # 0.1 m per rad
    return np.array(r)

def per_sample(p, d=None):
    X = np.eye(4); X[:3, :3] = R.from_rotvec(p[0:3]).as_matrix(); X[:3, 3] = p[3:6]
    Y = np.eye(4); Y[:3, :3] = R.from_rotvec(p[6:9]).as_matrix(); Y[:3, 3] = p[9:12]
    out = []
    for i in range(n):
        be = BE[i] if d is None else fk(Q[i], d)
        A = be @ Y; B = X @ CB[i]
        out.append((np.linalg.norm(A[:3, 3] - B[:3, 3]) * 1000, np.degrees(np.linalg.norm(R.from_matrix(B[:3, :3].T @ A[:3, :3]).as_rotvec()))))
    return np.array(out)

# init from OpenCV robot-world hand-eye (Shah): world=board? use calibrateRobotWorldHandEye(R_world2cam, t, R_base2gripper, t)
Rw2c = [c[:3, :3] for c in CB]; tw2c = [c[:3, 3] for c in CB]          # cam <- board(world)
Rb2g = [inv(b)[:3, :3] for b in BE]; tb2g = [inv(b)[:3, 3] for b in BE]  # ee <- base
for name, m in (('SHAH', cv2.CALIB_ROBOT_WORLD_HAND_EYE_SHAH), ('LI', cv2.CALIB_ROBOT_WORLD_HAND_EYE_LI)):
    Rb2w, tb2w, Rg2c, tg2c = cv2.calibrateRobotWorldHandEye(Rw2c, tw2c, Rb2g, tb2g, method=m)
    # base2world: board <- base ; gripper2cam: cam <- ee.  Not our unknowns directly (board on ee, cam fixed):
    print(name, 'base2world t', np.round(tb2w.ravel(), 3), 'gripper2cam t', np.round(tg2c.ravel(), 3))

# Our geometry: camera fixed in base, board fixed on ee.  BE_i Y = X CB_i.  Init X from camera_world.yaml guess.
cw = yaml.safe_load(open('/home/tan/f_project/data/calib/camera_world.yaml'))
Rcl = R.from_quat(cw['xyzw']).as_matrix()
Ropt = Rcl @ R.from_euler('xyz', [-np.pi / 2, 0, -np.pi / 2]).as_matrix()   # camera_link -> optical (ROS convention)
X0 = np.eye(4); X0[:3, :3] = Ropt; X0[:3, 3] = cw['xyz']
Y0 = inv(BE[0]) @ X0 @ CB[0]
p0 = np.r_[R.from_matrix(X0[:3, :3]).as_rotvec(), X0[:3, 3], R.from_matrix(Y0[:3, :3]).as_rotvec(), Y0[:3, 3]]
sol = least_squares(resid, p0, loss='soft_l1', f_scale=0.01)
ps = per_sample(sol.x)
print('\n== fit X,Y (no joint offsets): base->cam optical t', np.round(sol.x[3:6], 4))
print('   per-sample pos err mm / rot deg:'); [print(f'   {i:2d}  {e:6.1f} mm  {a:5.2f} deg') for i, (e, a) in enumerate(ps)]
print(f'   rms pos {np.sqrt((ps[:, 0] ** 2).mean()):.1f} mm, rms rot {np.sqrt((ps[:, 1] ** 2).mean()):.2f} deg')

# joint offsets: fit d (6) too
def resid_d(p, mask):
    d = np.zeros(6); d[mask] = p[12:]
    return resid(p[:12], d)
for mask in ([3], [4], [3, 4], [1, 2, 3, 4], [0, 1, 2, 3, 4, 5]):
    m = np.array(mask)
    s2 = least_squares(resid_d, np.r_[sol.x, np.zeros(len(m))], args=(m,), loss='soft_l1', f_scale=0.01)
    d = np.zeros(6); d[m] = s2.x[12:]
    ps2 = per_sample(s2.x[:12], d)
    print(f'\n== fit X,Y + offsets J{[k + 1 for k in mask]}: d deg {np.round(np.degrees(s2.x[12:]), 2)}  cam t {np.round(s2.x[3:6], 4)}'
          f'  rms pos {np.sqrt((ps2[:, 0] ** 2).mean()):.1f} mm rot {np.sqrt((ps2[:, 1] ** 2).mean()):.2f} deg  worst {ps2[:, 0].max():.1f} mm (#{ps2[:, 0].argmax()})')
X = np.eye(4); X[:3, :3] = R.from_rotvec(sol.x[0:3]).as_matrix(); X[:3, 3] = sol.x[3:6]
Xcl = X.copy(); Xcl[:3, :3] = X[:3, :3] @ R.from_euler('xyz', [-np.pi / 2, 0, -np.pi / 2]).as_matrix().T
print('\nbase->camera_link from fit (no offsets): t', np.round(Xcl[:3, 3], 4), ' vs camera_world.yaml', cw['xyz'])

# offsets + ratio scale per joint: q_real = k * q + d
def resid_dk(p, mask):
    m = len(mask); d = np.zeros(6); k = np.ones(6); d[mask] = p[12:12 + m]; k[mask] = p[12 + m:]
    r = []
    X = np.eye(4); X[:3, :3] = R.from_rotvec(p[0:3]).as_matrix(); X[:3, 3] = p[3:6]
    Y = np.eye(4); Y[:3, :3] = R.from_rotvec(p[6:9]).as_matrix(); Y[:3, 3] = p[9:12]
    for i in range(n):
        A = fk(k * Q[i], d) @ Y; B = X @ CB[i]
        r.extend(A[:3, 3] - B[:3, 3]); r.extend(0.1 * R.from_matrix(B[:3, :3].T @ A[:3, :3]).as_rotvec())
    return np.array(r)
for mask in ([4], [3, 4], [1, 2, 3, 4]):
    m = np.array(mask)
    s3 = least_squares(resid_dk, np.r_[sol.x, np.zeros(len(m)), np.ones(len(m))], args=(m,), loss='soft_l1', f_scale=0.01)
    d = np.zeros(6); k = np.ones(6); d[m] = s3.x[12:12 + len(m)]; k[m] = s3.x[12 + len(m):]
    r = resid_dk(s3.x, m).reshape(n, 6); pe = np.linalg.norm(r[:, :3], axis=1) * 1000; re = np.degrees(np.linalg.norm(r[:, 3:] / 0.1, axis=1))
    print(f'== offsets+ratio J{[j + 1 for j in mask]}: d deg {np.round(np.degrees(d[m]), 2)} k {np.round(k[m], 3)} cam t {np.round(s3.x[3:6], 4)}'
          f' rms {np.sqrt((pe ** 2).mean()):.1f} mm {np.sqrt((re ** 2).mean()):.2f} deg worst {pe.max():.1f} mm')
# repeatability: sample i vs i+20 (same commanded joints)
rep = [(np.linalg.norm(CB[i][:3, 3] - CB[i + 20][:3, 3]) * 1000,
        np.degrees(np.linalg.norm(R.from_matrix(CB[i][:3, :3].T @ CB[i + 20][:3, :3]).as_rotvec()))) for i in range(20)]
rep = np.array(rep); print('replay repeatability cam->board: median', np.round(np.median(rep, 0), 2), 'max', np.round(rep.max(0), 2), '(mm, deg)')
