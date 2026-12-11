#!/usr/bin/env python3
"""px4link.py <seconds> - quality of the PX4 serial link as ROS sees it (read-only)."""
import sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import VehicleLocalPosition, TimesyncStatus, VehicleOdometry, VehicleStatus, SensorCombined
class P(Node):
    def __init__(s):
        super().__init__('px4link_probe')
        s.t = {}; s.n = {}; s.gap = {}; s.rtt = []; s.xy = []; s.ev = 0
        for name, typ in (('vehicle_local_position', VehicleLocalPosition), ('sensor_combined', SensorCombined),
                          ('vehicle_status', VehicleStatus), ('timesync_status', TimesyncStatus)):
            s.create_subscription(typ, '/fmu/out/' + name, lambda m, k=name: s.cb(k, m), qos_profile_sensor_data)
        s.create_subscription(VehicleOdometry, '/fmu/in/vehicle_visual_odometry', lambda m: s.cb('IN_visual_odometry', m), qos_profile_sensor_data)
    def cb(s, k, m):
        now = time.monotonic()
        if k in s.t:
            s.gap.setdefault(k, []).append(now - s.t[k])
        s.t[k] = now; s.n[k] = s.n.get(k, 0) + 1
        if k == 'timesync_status': s.rtt.append(m.round_trip_time)
        if k == 'vehicle_local_position': s.xy.append((m.xy_valid, m.z_valid, m.x, m.y, m.z, m.dist_bottom, m.dist_bottom_valid))
rclpy.init(); p = P(); T = float(sys.argv[1]); t0 = time.monotonic()
while time.monotonic() - t0 < T: rclpy.spin_once(p, timeout_sec=0.05)
el = time.monotonic() - t0
for k in sorted(p.n):
    g = sorted(p.gap.get(k, [0]))
    print('%-24s %6.1f Hz  gap median %5.1f ms  99.9%% %6.1f ms  max %6.1f ms  n=%d' % (k, p.n[k] / el, 1e3 * g[len(g) // 2], 1e3 * g[min(len(g) - 1, int(0.999 * len(g)))], 1e3 * g[-1], p.n[k]))
if p.rtt:
    r = sorted(p.rtt); print('timesync round trip      median %d us  max %d us' % (r[len(r) // 2], r[-1]))
if p.xy:
    v = p.xy; print('local position           xy_valid %d/%d  z_valid %d/%d  last (%.2f, %.2f, %.2f)  dist_bottom %.2f valid=%s' % (
        sum(1 for a in v if a[0]), len(v), sum(1 for a in v if a[1]), len(v), v[-1][2], v[-1][3], v[-1][4], v[-1][5], v[-1][6]))
for k in ('vehicle_local_position', 'sensor_combined', 'vehicle_status', 'timesync_status', 'IN_visual_odometry'):
    if k not in p.n: print('%-24s NO MESSAGES' % k)
