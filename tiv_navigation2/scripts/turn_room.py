#!/usr/bin/env python3
"""Get out of a spot that is too narrow to turn in.

Action server /turn_room (type nav2_msgs/BackUp, called by the behavior tree when FollowPath is stuck). It looks in the
local costmap and the room map for the nearest place on the robot's own axis, forward or backward, at most max_dist away, where the
footprint can turn to the direction of the path. Then it drives there and turns, only through the behavior server
(backup, drive_on_heading, spin), so Nav2's own collision checks stay active.
"""
import math
import numpy as np
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from action_msgs.msg import GoalStatus
from nav2_msgs.action import BackUp, DriveOnHeading, Spin
from nav_msgs.msg import OccupancyGrid, Path
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def wrap(a):
    return math.remainder(a, 2 * math.pi)


class Checker:
    """Footprint against the lethal cells of an occupancy grid."""

    def __init__(self, cells, half_l, half_w):
        self.c, self.l, self.w = cells, half_l, half_w

    def free(self, x, y, a):
        dx, dy = self.c[:, 0] - x, self.c[:, 1] - y
        u, v = dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)
        return not ((np.abs(u) < self.l) & (np.abs(v) < self.w)).any()

    def turn_free(self, x, y, a, turn):
        n = max(1, int(abs(turn) / 0.08))
        return all(self.free(x, y, a + turn * k / n) for k in range(1, n + 1))


def choose(check, x, y, a, heading, max_dist, extra_cost=lambda px, py: 0.0, step=0.05):
    """Return (drive, turn) or None. heading(x, y) is the wanted direction at a place."""
    best = None
    for sign in (1, -1):
        for k in range(0 if sign == 1 else 1, int(round(max_dist / step)) + 1):
            s = sign * k * step
            px, py = x + s * math.cos(a), y + s * math.sin(a)
            if k and not check.free(px, py, a):
                break
            short = wrap(heading(px, py) - a)
            other = short - math.copysign(2 * math.pi, short)
            for turn, extra in ((short, 0.0), (other, 0.2)):
                cost = abs(s) + extra + (0.05 if s < 0 else 0.0) + extra_cost(px, py)
                if (best is None or cost < best[0]) and check.turn_free(px, py, a, turn):
                    best = (cost, s, turn)
    return best and best[1:]


def lethal(m):
    g = np.array(m.data, np.int16).reshape(m.info.height, m.info.width)
    j, i = np.nonzero(g == 100)
    r = m.info.resolution
    return np.c_[m.info.origin.position.x + (i + .5) * r, m.info.origin.position.y + (j + .5) * r]


def reverse(check, x, y, a, max_dist, step=0.05):
    """No place to turn: how far back is free, as (drive, 0) or None."""
    n = 0
    while (n + 1) * step <= max_dist + 1e-6 and check.free(x - (n + 1) * step * math.cos(a), y - (n + 1) * step * math.sin(a), a):
        n += 1
    return (-n * step, 0.0) if n >= 2 else None


class TurnRoom(Node):
    def __init__(self):
        super().__init__('turn_room')
        g = ReentrantCallbackGroup()
        p = self.declare_parameter
        self.l = p('half_length', 0.30).value + p('padding', 0.04).value
        self.w = p('half_width', 0.22).value + self.get_parameter('padding').value
        self.max_dist = p('max_dist', 0.5).value
        self.v_fwd, self.v_back = p('forward_speed', 0.08).value, p('backward_speed', 0.05).value
        self.grid = self.path = self.room = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self.on_grid, latched, callback_group=g)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_room, latched, callback_group=g)
        self.create_subscription(Path, '/plan', self.on_path, 1, callback_group=g)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.cl = {k: ActionClient(self, t, k, callback_group=g) for k, t in
                   (('backup', BackUp), ('drive_on_heading', DriveOnHeading), ('spin', Spin))}
        self.srv = ActionServer(self, BackUp, 'turn_room', self.run, callback_group=g,
                                cancel_callback=lambda _: CancelResponse.ACCEPT)

    def on_grid(self, m):
        self.grid = m

    def on_room(self, m):
        self.room = m

    def on_path(self, m):
        if m.poses:
            self.path = m

    def pose(self, frame, child):
        t = self.tf.lookup_transform(frame, child, Time(), Duration(seconds=0.3)).transform
        return t.translation.x, t.translation.y, yaw_of(t.rotation)

    def plan(self):
        m, path = self.grid, self.path
        if m is None or path is None:
            return None
        if (self.get_clock().now() - Time.from_msg(m.header.stamp)).nanoseconds > 2e9:
            self.get_logger().warn('local costmap is old, not moving')
            return None
        frame = m.header.frame_id
        x, y, a = self.pose(frame, 'base_footprint')
        ox, oy, oa = self.pose(frame, path.header.frame_id)
        p = np.array([(q.pose.position.x, q.pose.position.y) for q in path.poses])
        p = np.c_[ox + p[:, 0] * math.cos(oa) - p[:, 1] * math.sin(oa), oy + p[:, 0] * math.sin(oa) + p[:, 1] * math.cos(oa)]
        end = oa + yaw_of(path.poses[-1].pose.orientation)

        # already at the goal, only the final turn is missing: turn to the goal direction, best where the goal still counts
        at_goal = math.hypot(p[-1, 0] - x, p[-1, 1] - y) < 0.3

        def far(px, py):
            return 0.5 if at_goal and math.hypot(p[-1, 0] - px, p[-1, 1] - py) > 0.12 else 0.0

        def heading(px, py):
            if at_goal:
                return end
            d = np.hypot(p[:, 0] - px, p[:, 1] - py)
            i = int(d.argmin())
            ahead = np.nonzero(d[i:] > 0.35)[0]
            if not len(ahead):
                return end
            q = p[i + ahead[0]]
            return math.atan2(q[1] - py, q[0] - px)
        cells = lethal(m)
        if self.room is not None:
            # the room map and what was seen earlier: the lidar is blind behind and the local costmap forgets
            w = lethal(self.room)
            tx, ty, ta = self.pose(frame, self.room.header.frame_id)
            w = np.c_[tx + w[:, 0] * math.cos(ta) - w[:, 1] * math.sin(ta), ty + w[:, 0] * math.sin(ta) + w[:, 1] * math.cos(ta)]
            w = w[np.hypot(w[:, 0] - x, w[:, 1] - y) < self.max_dist + 0.5]
            u, v = w[:, 0] - x, w[:, 1] - y
            inside = (np.abs(u * math.cos(a) + v * math.sin(a)) < self.l) & (np.abs(-u * math.sin(a) + v * math.cos(a)) < self.w)
            cells = np.vstack([cells, w[~inside]])  # cells under the robot now are map or pose error
        # full margin (4 cm) first, then down to the 2 cm of the local costmap; Nav2's own check stays on while moving
        for less in (0.0, 0.01, 0.02):
            best = choose(Checker(cells, self.l - less, self.w - less), x, y, a, heading, self.max_dist, far)
            if best:
                return best
        return reverse(Checker(cells, self.l - 0.01, self.w - 0.01), x, y, a, self.max_dist)

    async def call(self, server, goal, parent):
        if not self.cl[server].server_is_ready():
            return False
        h = await self.cl[server].send_goal_async(goal)
        if not h.accepted:
            return False
        fut = h.get_result_async()
        timer = self.create_timer(0.1, lambda: parent.is_cancel_requested and h.cancel_goal_async())
        res = await fut
        self.destroy_timer(timer)
        return res.status == GoalStatus.STATUS_SUCCEEDED

    async def run(self, gh):
        ok = False
        try:
            best = self.plan()
        except Exception as e:  # no transform yet
            self.get_logger().warn(f'no plan: {e}')
            best = None
        if best is None:
            self.get_logger().info('no place to turn within reach')
        else:
            s, turn = best
            self.get_logger().info(f'drive {s:+.2f} m, turn {math.degrees(turn):+.0f} deg')
            ok = True
            if abs(s) > 0.01:
                goal = (DriveOnHeading if s > 0 else BackUp).Goal()
                speed = self.v_fwd if s > 0 else self.v_back
                goal.target.x, goal.speed = abs(s), speed
                goal.time_allowance = Duration(seconds=abs(s) / speed + 5).to_msg()
                ok = await self.call('drive_on_heading' if s > 0 else 'backup', goal, gh)
            if ok and not gh.is_cancel_requested and abs(turn) > 0.1:
                goal = Spin.Goal()
                goal.target_yaw = turn
                goal.time_allowance = Duration(seconds=abs(turn) / 0.2 + 5).to_msg()
                ok = await self.call('spin', goal, gh)
        if gh.is_cancel_requested:
            gh.canceled()
        elif ok:
            gh.succeed()
        else:
            gh.abort()
        return BackUp.Result()


def main():
    rclpy.init()
    n = TurnRoom()
    ex = MultiThreadedExecutor(4)
    ex.add_node(n)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
