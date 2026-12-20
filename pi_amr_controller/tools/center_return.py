#!/usr/bin/env python3
"""After a spin, drive the robot centre back to where it started, measured by lidar.

usage: center_return.py SCAN0.npy YAW_GUESS_DEG [TOL_CM] [MAX_ITERS]
SCAN0.npy is the scan_pose.py snapshot taken before the spin. Each iteration: median
snapshot -> ICP vs SCAN0 -> centre offset (start frame) -> translate by the opposite in the
current robot frame with /cmd_vel (no rotation), at SPEED m/s, then turn back to YAW_GUESS as a pure spin
(IMU P-loop, lidar yaw error folded in), then re-measure. Stops if the offset grows.
Prints one line per iteration and a final 'RESULT' line (start frame, REP-103, cm).
"""
import sys, math, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Imu
from geometry_msgs.msg import Twist
sys.path.insert(0, __file__.rsplit("/", 1)[0])
from scan_pose import icp, LASER_X

SPEED = 0.06          # m/s translation speed
STEP_GAIN = 0.8       # 19:59 run: translation moved ~1.3x the command
MAX_STEP = 0.15       # m, refuse to move further than this in one step (safety)

scan0 = np.load(sys.argv[1]); yaw_guess = float(sys.argv[2])
tol = float(sys.argv[3]) / 100 if len(sys.argv) > 3 else 0.015
iters = int(sys.argv[4]) if len(sys.argv) > 4 else 3

rclpy.init(); node = Node("center_return")
pub = node.create_publisher(Twist, "/cmd_vel", 10)
scans = []
node.create_subscription(LaserScan, "/scan", lambda m: scans.append(m), qos_profile_sensor_data)
gyro = {"t": None, "yaw": 0.0}          # IMU-integrated yaw (rad) since start


def imu_cb(m):
    now = time.time()
    if gyro["t"] is not None: gyro["yaw"] += m.angular_velocity.z * (now - gyro["t"])
    gyro["t"] = now


node.create_subscription(Imu, "/imu/data", imu_cb, qos_profile_sensor_data)
KP_YAW, WZ_MAX = 1.5, 0.3
hold = {"target": None}                 # IMU yaw to hold while translating


def send(vx, vy, dur):
    end = time.time() + dur
    while time.time() < end:
        t = Twist(); t.linear.x = float(vx); t.linear.y = float(vy)
        if hold["target"] is not None:
            w = KP_YAW * (hold["target"] - gyro["yaw"])
            t.angular.z = float(math.copysign(min(WZ_MAX, max(0.08, abs(w))), w))
        pub.publish(t)
        rclpy.spin_once(node, timeout_sec=0.05)


def snapshot(n=10):
    scans.clear()
    while len(scans) < n: rclpy.spin_once(node, timeout_sec=0.2)
    m = scans[0]
    r = np.median(np.array([s.ranges for s in scans], dtype=float), axis=0)
    a = m.angle_min + np.arange(len(r)) * m.angle_increment
    ok = np.isfinite(r) & (r > 0.15) & (r < 15.0)
    return np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]


def measure(yaw_deg):
    cur = snapshot()[::2]
    best = None
    for g in (yaw_deg, yaw_deg - 8, yaw_deg + 8):
        try:
            R, t, rms, frac = icp(cur, scan0, math.radians(g), iters=35)
        except RuntimeError:
            continue
        if best is None or rms < best[2]: best = (R, t, rms, frac)
    if best is None: raise RuntimeError("ICP failed")
    R, t, rms, frac = best
    off = np.array([LASER_X, 0.0])
    tb = off + t - R @ off
    return tb, math.degrees(math.atan2(R[1, 0], R[0, 0])), rms


try:
    yaw = yaw_guess; prev_dist = 1e9
    for i in range(iters + 1):
        tb, yaw, rms = measure(yaw); g0 = gyro["yaw"]
        dist = float(np.hypot(*tb))
        print(f"iter {i}: centre x={tb[0]*100:+.1f} y={tb[1]*100:+.1f} cm  yaw={yaw:+.1f} deg  "
              f"|d|={dist*100:.1f} cm  icp rms {rms*100:.1f} cm", flush=True)
        if (dist < tol and abs(yaw - yaw_guess) < 2.0) or i == iters: break
        if rms > 0.03: print("ICP rms too high, stop"); break
        if dist > MAX_STEP: print("offset too large, stop (safety)"); break
        if dist > prev_dist + 0.01: print("offset grew, stop (safety)"); break
        prev_dist = dist
        y = math.radians(yaw)
        # move by -tb (start frame) expressed in the current robot frame
        dx = math.cos(y) * -tb[0] + math.sin(y) * -tb[1]
        dy = -math.sin(y) * -tb[0] + math.cos(y) * -tb[1]
        dur = STEP_GAIN * dist / SPEED
        # translate without heading hold: with wz != 0 the controller adds the spin-drift
        # compensation (vy = -0.26*wz ...), which made the 19:56 run overshoot 2-3x.
        hold["target"] = None
        if dist >= tol:
            send(dx / dist * SPEED, dy / dist * SPEED, dur)
            send(0, 0, 0.8)
        # then turn back to the target heading as a pure (compensated) spin, IMU-referenced
        yaw_now_lidar = yaw + math.degrees(gyro["yaw"] - g0)  # lidar yaw at measure + IMU change since
        hold["target"] = gyro["yaw"] + math.radians(yaw_guess - yaw_now_lidar)
        end = time.time() + 4.0
        while time.time() < end and abs(hold["target"] - gyro["yaw"]) > math.radians(0.8):
            send(0, 0, 0.05)
        hold["target"] = None
        send(0, 0, 0.8)
    print(f"RESULT x={tb[0]*100:+.1f} cm y={tb[1]*100:+.1f} cm yaw={yaw:+.1f} deg")
finally:
    hold["target"] = None; send(0, 0, 0.5); node.destroy_node(); rclpy.shutdown()
