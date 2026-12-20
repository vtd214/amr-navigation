#!/usr/bin/env python3
"""Measure the robot-centre displacement between two lidar snapshots (no floor sketch needed).

usage:
  scan_pose.py snap OUT.npy [N_SCANS]       median of N scans (default 20) -> 2D points, laser frame
  scan_pose.py diff BEFORE.npy AFTER.npy [YAW_GUESS_DEG]
      ICP aligns AFTER onto BEFORE, prints the robot centre (base_link) pose of AFTER in the
      BEFORE base frame, REP-103: x forward, y left, cm; yaw deg.
Laser mount (amr.urdf laser_joint): base_link -> laser_frame = (0.16458, 0, 0), no rotation.
"""
import sys, math
import numpy as np

LASER_X = 0.16458


def snap(out, n):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    rclpy.init(); node = Node("scan_snap"); scans = []
    def cb(m): scans.append(m)
    node.create_subscription(LaserScan, "/scan", cb, qos_profile_sensor_data)
    while len(scans) < n: rclpy.spin_once(node, timeout_sec=0.2)
    m = scans[0]
    r = np.median(np.array([s.ranges for s in scans], dtype=float), axis=0)
    a = m.angle_min + np.arange(len(r)) * m.angle_increment
    ok = np.isfinite(r) & (r > 0.15) & (r < 15.0)
    pts = np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]
    np.save(out, pts); print(f"saved {len(pts)} points -> {out}")


def icp(src, dst, yaw0, iters=60):
    """Find R,t with dst ~ R @ src + t."""
    c, s = math.cos(yaw0), math.sin(yaw0)
    R = np.array([[c, -s], [s, c]]); t = np.zeros(2)
    gate = 0.5
    for i in range(iters):
        p = src @ R.T + t
        d2 = ((p[:, None, :] - dst[None, :, :]) ** 2).sum(-1)
        j = d2.argmin(1); dist = np.sqrt(d2[np.arange(len(p)), j])
        k = dist < gate
        if k.sum() < 30: raise RuntimeError("too few matches")
        A, B = p[k], dst[j[k]]
        ma, mb = A.mean(0), B.mean(0)
        U, _, Vt = np.linalg.svd((A - ma).T @ (B - mb))
        dR = Vt.T @ U.T
        if np.linalg.det(dR) < 0: Vt[1] *= -1; dR = Vt.T @ U.T
        dt = mb - dR @ ma
        R, t = dR @ R, dR @ t + dt
        gate = max(0.05, gate * 0.8)
    rms = math.sqrt((dist[k] ** 2).mean())
    return R, t, rms, k.mean()


def diff(before, after, yaw_deg):
    b, a = np.load(before), np.load(after)
    best = None
    for g in (yaw_deg, yaw_deg - 10, yaw_deg + 10):
        try:
            R, t, rms, frac = icp(a, b, math.radians(g))
        except RuntimeError:
            continue
        if best is None or rms < best[2]: best = (R, t, rms, frac)
    R, t, rms, frac = best
    # laser pose of AFTER in BEFORE laser frame = (R, t). Base pose: T_bl * T_l * T_bl^-1
    off = np.array([LASER_X, 0.0])
    tb = off + t - R @ off
    yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    print(f"centre x={tb[0]*100:+.1f} cm  y={tb[1]*100:+.1f} cm  yaw={yaw:+.1f} deg  "
          f"(icp rms {rms*100:.1f} cm, inliers {frac*100:.0f}%)")


if __name__ == "__main__":
    if sys.argv[1] == "snap":
        snap(sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 20)
    else:
        diff(sys.argv[2], sys.argv[3], float(sys.argv[4]) if len(sys.argv) > 4 else 0.0)
