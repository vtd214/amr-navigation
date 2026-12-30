#!/usr/bin/env python3
"""Drop stray lidar returns before they reach the Nav2 costmaps: /scan -> /scan_filtered.

The TiM5xx on TIV returns one or two lone beams closer than 0.8 m in about 90 % of the scans, some of
them inside the robot body. One such point makes the controller believe it is in collision and stop.
A real object seen from < 0.8 m covers at least three beams (0.333 deg) unless it is thinner than about 1 cm.
It also returns groups of 3-12 beams 5-20 cm from the lens that are not there (2026-12-29). Closer than 0.8 m, groups of
max_beams beams and groups narrower than 1 cm are dropped (set to NaN: neither marked nor used for clearing).
Wider groups are always kept, also inside the body, so a covered lidar still stops the robot.
AMCL keeps using the raw /scan.

It also stops the robot when the lidar goes silent: with no /scan for scan_timeout seconds every Nav2 goal is cancelled
(the costmaps would keep their last picture and the robot would drive blind). Send the goal again once /scan is back.
"""
import time
import numpy as np
import rclpy
from action_msgs.srv import CancelGoal
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

BEAM = 0.00582  # rad between two beams


def stray(r, near, max_beams):
    """Mask of the beams in groups of at most max_beams neighbours, or narrower than 1 cm, whose nearest range is below near."""
    q = np.where(np.isfinite(r) & (r > 0.0), r, 99.0)
    cut = np.flatnonzero(np.abs(np.diff(q)) > 0.05 + 0.03 * np.minimum(q[1:], q[:-1])) + 1
    start = np.r_[0, cut]
    size = np.diff(np.r_[start, len(q)])
    rmin = np.minimum.reduceat(q, start)
    drop = ((size <= max_beams) | (size * rmin * BEAM < 0.010)) & (rmin < near)
    return np.repeat(drop, size)


class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_filter')
        self.near = self.declare_parameter('near', 0.8).value
        self.max_beams = self.declare_parameter('max_beams', 2).value
        self.pub = self.create_publisher(LaserScan, 'scan_filtered', qos_profile_sensor_data)
        self.timeout = self.declare_parameter('scan_timeout', 1.0).value
        self.last = None  # nothing to guard before the first scan
        self.lost = False
        self.cancel = [self.create_client(CancelGoal, a + '/_action/cancel_goal') for a in
                       ('follow_waypoints', 'navigate_through_poses', 'navigate_to_pose')]
        self.create_timer(0.1, self.watch)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

    def watch(self):
        if self.last is None or time.monotonic() - self.last < self.timeout:
            return
        if not self.lost:
            self.lost = True
            self.get_logger().error(f'no /scan for {self.timeout:.1f} s: cancelling the Nav2 goals')
        for c in self.cancel:  # empty request = all goals; repeated, so a goal sent while blind is cancelled too
            if c.service_is_ready():
                c.call_async(CancelGoal.Request())

    def on_scan(self, msg):
        self.last = time.monotonic()
        if self.lost:
            self.lost = False
            self.get_logger().info('/scan is back, goals are accepted again')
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
