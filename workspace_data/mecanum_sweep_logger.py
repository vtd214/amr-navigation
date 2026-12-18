#!/usr/bin/env python3
"""ROS 2 Humble mecanum velocity sweep + wheel telemetry CSV logging.

Default: +0.10 to +0.70 m/s in 0.10 steps, 10 seconds per stage.
Full 2.00 m/s is blocked by default because the current FF calibration saturates
at approximately 0.95 m/s, and full robot speed has not been qualified.
"""
import argparse
import csv
import math
import os
import sys
import time
from collections import defaultdict

import rclpy
from geometry_msgs.msg import Twist
from amr_common.msg import WheelTelemetry

WHEELS = ('m1_fl', 'm2_fr', 'm3_rl', 'm4_rr')
HEADER = [
    'time_unix_s', 'elapsed_s', 'stage', 'stage_elapsed_s',
    'cmd_vx_mps', 'cmd_vy_mps', 'cmd_wz_radps',
]
for w in WHEELS:
    HEADER += [f'{w}_expected_mps', f'{w}_telemetry_target_mps',
               f'{w}_measured_mps', f'{w}_error_mps',
               f'{w}_abs_error_pct', f'{w}_reported_kp',
               f'{w}_reported_ki', f'{w}_reported_kd']
HEADER += ['vx_est_mps', 'vy_est_mps', 'wz_est_radps', 'telemetry_interval_ms',
           'reported_pid_note']


def vector4(values):
    try:
        data = list(values)
    except (TypeError, ValueError):
        data = []
    return [float(data[i]) if i < len(data) else math.nan for i in range(4)]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--max-speed', type=float, default=0.7, help='Last velocity step; default 0.7 m/s')
    p.add_argument('--step', type=float, default=0.1, help='Velocity step; default 0.1 m/s')
    p.add_argument('--duration', type=float, default=10.0, help='Seconds per step; default 10')
    p.add_argument('--output', default='mecanum_sweep.csv', help='Path to raw CSV')
    p.add_argument('--acknowledge-high-speed-risk', action='store_true',
                   help='Required to request >0.7 m/s; does not make the robot safe')
    p.add_argument('--max-tracking-error', type=float, default=0.20,
                   help='Abort if any wheel error > threshold for 2 seconds after initial ramp')
    args = p.parse_args()
    if args.max_speed <= 0 or args.max_speed > 2.0 or args.step <= 0 or args.duration < 5:
        p.error('Require 0 < max-speed <= 2.0, step > 0, duration >= 5 s')
    if args.max_speed > 0.7 and not args.acknowledge_high_speed_risk:
        p.error('Over 0.7 m/s blocked: FF reaches PWM ceiling around 0.95 m/s. '
                'Review hardware and safety first; then use --acknowledge-high-speed-risk')
    stages = [round(i * args.step, 4) for i in range(1, int(args.max_speed / args.step + 1e-6) + 1)]
    if not stages:
        p.error('No stages selected')
    if stages[-1] < args.max_speed - 1e-5:
        p.error('max-speed must be a multiple of step')

    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('mecanum_sweep_logger')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    stats = defaultdict(lambda: [[] for _ in range(4)])
    first_t = time.monotonic()
    last_msg_t = None
    n_msgs = 0
    running = False
    current_cmd = 0.0
    current_stage = 0
    stage_start = first_t
    last_feedback_t = None
    bad_error_since = None
    aborted = None

    def publish_zero():
        pub.publish(Twist())

    with open(args.output, 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=HEADER)
        writer.writeheader()

        def on_feedback(msg):
            nonlocal last_msg_t, n_msgs, last_feedback_t, bad_error_since, aborted
            now = time.monotonic()
            dt_ms = '' if last_msg_t is None else (now - last_msg_t) * 1000.0
            last_msg_t = now
            last_feedback_t = now
            n_msgs += 1
            measured = vector4(msg.current_velocity)
            reported_target = vector4(msg.target_velocity)
            kps = vector4(msg.kp)
            kis = vector4(msg.ki)
            kds = vector4(msg.kd)
            row = dict(time_unix_s=f'{time.time():.6f}',
                       elapsed_s=round(now-first_t, 4),
                       stage=current_stage if running else 0,
                       stage_elapsed_s=round(now-stage_start, 4) if running else 0,
                       cmd_vx_mps=current_cmd,
                       cmd_vy_mps=0.0, cmd_wz_radps=0.0,
                       telemetry_interval_ms=dt_ms,
                       reported_pid_note='These are ROS telemetry fields, not verified internal STM32 PID gains')
            for i, w in enumerate(WHEELS):
                expected = current_cmd
                err = expected - measured[i]
                row[f'{w}_expected_mps'] = expected
                row[f'{w}_telemetry_target_mps'] = reported_target[i]
                row[f'{w}_measured_mps'] = measured[i]
                row[f'{w}_error_mps'] = err
                row[f'{w}_abs_error_pct'] = abs(err)/abs(expected)*100 if expected else ''
                row[f'{w}_reported_kp'] = kps[i]
                row[f'{w}_reported_ki'] = kis[i]
                row[f'{w}_reported_kd'] = kds[i]
                if running and now-stage_start >= 4.0:
                    stats[current_stage][i].append(err)
            v1,v2,v3,v4=measured
            k=0.4  # MECANUM_BASE_X_M + MECANUM_BASE_Y_M (current STM32 config)
            row['vx_est_mps']=(v1+v2+v3+v4)/4
            row['vy_est_mps']=(-v1+v2+v3-v4)/4
            row['wz_est_radps']=(-v1+v2-v3+v4)/(4*k)
            writer.writerow(row)
            if n_msgs % 50 == 0:
                f.flush()
            # Tracking safety abort; skip first 4 s to allow acceleration ramp.
            if running and now-stage_start >= 4.0:
                large = any(math.isfinite(v) and abs(current_cmd-v) > args.max_tracking_error
                            for v in measured)
                if large:
                    if bad_error_since is None:
                        bad_error_since = now
                    elif now-bad_error_since > 2.0:
                        aborted = f'Persistent wheel tracking error > {args.max_tracking_error} m/s'
                else:
                    bad_error_since = None

        subscription = node.create_subscription(WheelTelemetry, '/wheel_telemetry', on_feedback, 50)
        try:
            print('Waiting up to 5 seconds for /wheel_telemetry ...', flush=True)
            deadline = time.monotonic()+5
            while rclpy.ok() and last_feedback_t is None and time.monotonic()<deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            if last_feedback_t is None:
                raise RuntimeError('No /wheel_telemetry received. Motor command NOT sent.')
            print('Telemetry received. Starting sweep. Keep independent motor-power cut-off accessible.', flush=True)
            next_pub = time.monotonic()
            for stage_index, velocity in enumerate(stages, 1):
                current_stage = stage_index
                current_cmd = velocity
                stage_start = time.monotonic()
                bad_error_since = None
                running = True
                print(f'STAGE {stage_index:02d}/{len(stages)} target={velocity:.2f} m/s for {args.duration:g}s', flush=True)
                while rclpy.ok() and time.monotonic()-stage_start < args.duration:
                    now = time.monotonic()
                    if now >= next_pub:
                        twist = Twist()
                        twist.linear.x = velocity
                        pub.publish(twist)
                        next_pub = now + 0.05  # ~20 Hz
                    rclpy.spin_once(node, timeout_sec=0.01)
                    if last_feedback_t is None or time.monotonic()-last_feedback_t > 0.6:
                        raise RuntimeError('Telemetry lost for >0.6 s; aborting')
                    if aborted:
                        raise RuntimeError(aborted)
            print('Requested stages complete.', flush=True)
        except (KeyboardInterrupt, RuntimeError) as exc:
            print(f'ABORT: {exc}', file=sys.stderr, flush=True)
        finally:
            running = False
            current_cmd = 0.0
            current_stage = 0
            # Repeated zero commands plus STM32 watchdog; not a hardware E-stop.
            print('Sending zero Twist for 2 s ...', flush=True)
            stop_until = time.monotonic()+2
            while rclpy.ok() and time.monotonic()<stop_until:
                publish_zero()
                rclpy.spin_once(node, timeout_sec=0.05)
            f.flush()
            print(f'Raw CSV: {os.path.abspath(args.output)}; telemetry messages: {n_msgs}', flush=True)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

    report = os.path.splitext(args.output)[0]+'_summary.csv'
    with open(report, 'w', newline='', encoding='utf-8') as f:
        out = csv.writer(f)
        out.writerow(['stage','target_mps','motor','samples_after_ramp','mean_measured_mps',
                      'mean_error_mps','MAE_mps','RMSE_mps','MAE_pct'])
        for stage, velocity in enumerate(stages,1):
            for i,w in enumerate(WHEELS):
                es=stats[stage][i]
                if es:
                    mean_err=sum(es)/len(es)
                    mae=sum(abs(e) for e in es)/len(es)
                    rmse=math.sqrt(sum(e*e for e in es)/len(es))
                    out.writerow([stage, velocity, w, len(es), velocity-mean_err,
                                  mean_err, mae, rmse, mae/velocity*100])
                else:
                    out.writerow([stage,velocity,w,0,'','','','',''])
    print(f'Summary CSV: {os.path.abspath(report)}', flush=True)


if __name__ == '__main__':
    main()
