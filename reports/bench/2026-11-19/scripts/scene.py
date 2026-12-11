import sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2, Image, Imu
class P(Node):
    def __init__(s):
        super().__init__('scene_probe')
        s.obs = []; s.lm = []; s.img = {}; s.acc = []; s.gyr = []; s.topics = []
        be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)
        for q in (be, 10):
            s.create_subscription(PointCloud2, '/visual_slam/vis/observations_cloud', lambda m: s.obs.append(m.width * m.height), q)
            s.create_subscription(PointCloud2, '/visual_slam/vis/landmarks_cloud', lambda m: s.lm.append(m.width * m.height), q)
        for t in ('/camera0/infra1/image_rect_raw', '/camera0/realsense_splitter_node/output/infra_1', '/camera0/realsense_splitter_node/output/depth'):
            s.create_subscription(Image, t, lambda m, t=t: s.im(t, m), qos_profile_sensor_data)
        s.create_subscription(Imu, '/camera0/imu', s.imu, qos_profile_sensor_data)
    def im(s, t, m):
        a = np.frombuffer(m.data, dtype=np.uint16 if '16' in m.encoding else np.uint8)
        if 'depth' in t:
            v = a[a > 0]; s.img.setdefault(t, []).append((m.width, m.height, 100.0 * v.size / max(a.size, 1), float(np.median(v)) / 1000.0 if v.size else 0, 0, 0))
        else:
            g = a.reshape(m.height, -1)[:, :m.width].astype(np.float32)
            gx = np.abs(np.diff(g, axis=1)).mean()
            s.img.setdefault(t, []).append((m.width, m.height, float(g.mean()), float(g.std()), float(gx), float((g > 250).mean() * 100)))
    def imu(s, m):
        s.acc.append((m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)); s.gyr.append((m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))
rclpy.init(); p = P(); t0 = time.monotonic()
while time.monotonic() - t0 < 6: rclpy.spin_once(p, timeout_sec=0.05)
med = lambda v: sorted(v)[len(v) // 2] if v else None
print('cuVSLAM observations per frame: median %s (n=%d)   landmarks: median %s (n=%d)' % (med(p.obs), len(p.obs), med(p.lm), len(p.lm)))
for t, v in p.img.items():
    a = np.array(v)
    if 'depth' in t: print('%-52s %dx%d  valid depth %.0f %%  median range %.2f m  (n=%d)' % (t, a[0, 0], a[0, 1], a[:, 2].mean(), np.median(a[:, 3]), len(v)))
    else: print('%-52s %dx%d  brightness %.0f  contrast(std) %.0f  mean gradient %.1f  saturated %.1f %%  (n=%d)' % (t, a[0, 0], a[0, 1], a[:, 2].mean(), a[:, 3].mean(), a[:, 4].mean(), a[:, 5].mean(), len(v)))
if p.acc:
    a = np.array(p.acc); g = np.array(p.gyr)
    print('IMU %d Hz  |acc| %.3f  acc std %.3f %.3f %.3f  gyro mean %.4f %.4f %.4f  gyro std %.4f' % (len(a) / 6, np.linalg.norm(a.mean(0)), *a.std(0), *g.mean(0), g.std(0).max()))
