import sys, rclpy, numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from diagnostic_msgs.msg import DiagnosticArray
rclpy.init(); n = rclpy.create_node('render'); got = {}
def cb(k):
    def f(m):
        if m.width: got[k] = read_points_numpy(m, ['x','y','z'], skip_nans=True)
    return f
def dg(m):
    for s in m.status:
        if s.name == 'ar4_perception/preprocessor' and s.message == 'Preprocessed cloud': got['diag'] = {v.key: v.value for v in s.values}
n.create_subscription(PointCloud2, '/camera/depth/points', cb('raw'), qos_profile_sensor_data)
n.create_subscription(PointCloud2, '/perception/preprocessed_points', cb('out'), qos_profile_sensor_data)
n.create_subscription(DiagnosticArray, '/diagnostics', dg, 10)
for _ in range(150):  # ~30 s max
    rclpy.spin_once(n, timeout_sec=0.2)
    if {'raw','out','diag'} <= got.keys(): break
raw, out, d = got['raw'], got['out'], got['diag']
fig, ax = plt.subplots(1, 2, figsize=(14, 6), constrained_layout=True)
for a, p, t in ((ax[0], raw, f'Raw /camera/depth/points ({len(raw)} pts)'),
                (ax[1], out, f'Filtered ROI→Voxel 3 mm→SOR ({len(out)} pts, {float(d["processing_ms"]):.0f} ms)')):
    sc = a.scatter(p[:,0], p[:,1], c=p[:,2], s=0.3 if a is ax[0] else 1.0, cmap='viridis_r', vmin=0.60, vmax=0.73, rasterized=True)
    a.set_title(t); a.set_xlabel('x [m]'); a.set_ylabel('y [m]'); a.set_aspect('equal')
    a.set_xlim(-0.4, 0.4); a.set_ylim(0.32, -0.32)
fig.colorbar(sc, ax=ax, label='z = depth from camera [m] (camera_depth_optical_frame)', shrink=0.8)
fig.suptitle('Astra Pro, camera ~0.75 m above table — top view in camera frame')
fig.savefig(sys.argv[1], dpi=150); print(sys.argv[1], d)
