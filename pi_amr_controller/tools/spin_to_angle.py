#!/usr/bin/env python3
"""Spin in place until the /imu/data-integrated yaw reaches a target, then stop.

usage: spin_to_angle.py OUT.csv WZ TARGET_DEG [TIMEOUT_S]
Publishes /cmd_vel (0, 0, WZ) at 20 Hz. Ramps |wz| down linearly over the last 15 deg (min 0.08 rad/s), stops when |integrated yaw| >= TARGET_DEG
or after TIMEOUT_S (default 8). Then sends zero for 3 s and keeps integrating to
measure the overshoot after the stop command.
"""
import csv, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu

out, wz = sys.argv[1], float(sys.argv[2])
target = abs(float(sys.argv[3]))
timeout = float(sys.argv[4]) if len(sys.argv) > 4 else 8.0
rclpy.init(); node = Node("spin_to_angle")
pub = node.create_publisher(Twist, "/cmd_vel", 10)
imu = []
def cb(m): imu.append((time.time(), m.angular_velocity.z))
node.create_subscription(Imu, "/imu/data", cb, qos_profile_sensor_data)

def integ(t0):
    s = [x for x in imu if x[0] >= t0]
    return sum(0.5 * (a[1] + b[1]) * (b[0] - a[0]) for a, b in zip(s, s[1:])) * 57.29578

def send(w, dur):
    end = time.time() + dur
    while time.time() < end:
        t = Twist(); t.angular.z = float(w); pub.publish(t)
        rclpy.spin_once(node, timeout_sec=0.05)

phases = []
try:
    t0 = time.time()
    while not imu and time.time() - t0 < 5: rclpy.spin_once(node, timeout_sec=0.1)
    if not imu: raise RuntimeError("no /imu/data")
    phases.append(("rest0", time.time())); send(0.0, 1.5)
    ts = time.time(); phases.append(("move", ts)); reason = "timeout"
    RAMP_DEG, WZ_MIN = 15.0, 0.08   # slow down over the last 15 deg
    while time.time() - ts < timeout:
        done = abs(integ(ts))
        left = target - done
        if left <= 0.0: reason = "target"; break
        mag = abs(wz) if left >= RAMP_DEG else max(WZ_MIN, abs(wz) * left / RAMP_DEG)
        send(mag if wz > 0 else -mag, 0.05)
    tstop = time.time(); at_stop = integ(ts)
    phases.append(("rest1", tstop)); send(0.0, 3.0)
    total = integ(ts)
    print(f"STOP reason={reason} t_move={tstop-ts:.2f}s yaw_at_stop={at_stop:+.1f} deg "
          f"yaw_final={total:+.1f} deg overshoot_after_stop={total-at_stop:+.1f} deg", flush=True)
except (KeyboardInterrupt, RuntimeError) as e:
    print("ABORT", e, flush=True)
finally:
    for _ in range(30):
        pub.publish(Twist()); rclpy.spin_once(node, timeout_sec=0.05)
    phases.append(("end", time.time()))
with open(out, "w", newline="") as f:
    w = csv.writer(f); w.writerow(["src", "t", "a"])
    for p in phases: w.writerow(["phase", p[1], p[0]])
    for r in imu: w.writerow(["imu", *r])
node.destroy_node(); rclpy.shutdown()
