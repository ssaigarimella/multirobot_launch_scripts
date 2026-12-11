import sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
class P(Node):
    def __init__(s):
        super().__init__('obs_watch'); s.obs = []; s.pos = None
        be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)
        for q in (be, 10):
            s.create_subscription(PointCloud2, '/visual_slam/vis/observations_cloud', lambda m: s.obs.append(m.width * m.height), q)
        s.create_subscription(Odometry, '/visual_slam/tracking/odometry', s.od, be)
    def od(s, m): s.pos = (m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z)
rclpy.init(); p = P(); T = float(sys.argv[1]); step = float(sys.argv[2]); t0 = time.monotonic(); nxt = step
while time.monotonic() - t0 < T:
    rclpy.spin_once(p, timeout_sec=0.05)
    if time.monotonic() - t0 >= nxt:
        v = sorted(p.obs); p.obs = []
        print('%s  observations per frame: median %s min %s max %s (n=%d)  position %s' % (time.strftime('%H:%M:%S'), v[len(v) // 2] if v else None, v[0] if v else None, v[-1] if v else None, len(v),
              '(%.2f, %.2f, %.2f)' % p.pos if p.pos else None), flush=True)
        nxt += step
