#!/usr/bin/env python3
"""Drop stray lidar returns before they reach the Nav2 costmaps: /scan -> /scan_filtered.

The TiM5xx on TIV returns one or two lone beams closer than 0.8 m in about 90 % of the scans, some of
them inside the robot body. One such point makes the controller believe it is in collision and stop.
A real object seen from < 0.8 m covers at least three beams (0.333 deg) unless it is thinner than about 1 cm.
Only lone groups of max_beams beams are dropped (set to NaN: neither marked nor used for clearing).
Larger groups are always kept, also inside the body, so a covered lidar still stops the robot.
AMCL keeps using the raw /scan.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def stray(r, near, max_beams):
    """Mask of the beams in groups of at most max_beams neighbours whose nearest range is below near."""
    q = np.where(np.isfinite(r) & (r > 0.0), r, 99.0)
    cut = np.flatnonzero(np.abs(np.diff(q)) > 0.05 + 0.03 * np.minimum(q[1:], q[:-1])) + 1
    start = np.r_[0, cut]
    size = np.diff(np.r_[start, len(q)])
    drop = (size <= max_beams) & (np.minimum.reduceat(q, start) < near)
    return np.repeat(drop, size)


class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_filter')
        self.near = self.declare_parameter('near', 0.8).value
        self.max_beams = self.declare_parameter('max_beams', 2).value
        self.pub = self.create_publisher(LaserScan, 'scan_filtered', qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        r = np.array(msg.ranges, dtype=np.float32)
        if len(r):
            drop = stray(r, self.near, self.max_beams)
            r[drop | (r < 0.05)] = np.nan  # the driver reports range_min 0, so a 0.0 would count as a point
            msg.ranges = r.tolist()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
