#!/usr/bin/env python3
"""thermal_rates.py - output rate of the visual odometry and of the mapper,
one row per second. Runs INSIDE the drone's container, next to the stack.

Read-only: it subscribes to three small topics and never publishes. Heavy
topics (images, ESDF clouds) are not subscribed, so the probe adds almost no
load of its own. Started by thermal_bench.sh with a UDP-only Fast DDS profile
so that `fleet_ctl stop` (which deletes /dev/shm segments) cannot break it.

    python3 thermal_rates.py <out.csv>

Columns: t_unix, dt_s, n_vo, n_depth, n_esdf   (messages in the last dt_s)
    n_vo     /visual_slam/tracking/odometry     visual odometry output
    n_depth  /camera0/depth/camera_info         depth frames from the camera
    n_esdf   /nvblox_node/esdf_slice_bounds     one per distance-field update
                                                of the mapper ("mapping rate")
"""
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data

from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo
from visualization_msgs.msg import Marker


class Rates(Node):
    def __init__(self, out):
        super().__init__('thermal_rates')
        self.n = dict(vo=0, depth=0, esdf=0)
        be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=20)
        self.create_subscription(Odometry, '/visual_slam/tracking/odometry',
                                 lambda m: self.tick('vo'), be)
        self.create_subscription(CameraInfo, '/camera0/depth/camera_info',
                                 lambda m: self.tick('depth'), qos_profile_sensor_data)
        self.create_subscription(Marker, '/nvblox_node/esdf_slice_bounds',
                                 lambda m: self.tick('esdf'), 5)
        new = not os.path.exists(out) or os.path.getsize(out) == 0
        self.f = open(out, 'a', buffering=1)
        if new:
            self.f.write('t_unix,dt_s,n_vo,n_depth,n_esdf\n')
        self.t0 = time.time()
        self.create_timer(1.0, self.emit)

    def tick(self, k):
        self.n[k] += 1

    def emit(self):
        t = time.time()
        self.f.write('%.3f,%.3f,%d,%d,%d\n' % (t, t - self.t0, self.n['vo'],
                                               self.n['depth'], self.n['esdf']))
        self.t0 = t
        self.n = dict(vo=0, depth=0, esdf=0)


def main():
    rclpy.init()
    node = Rates(sys.argv[1])
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
