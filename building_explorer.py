#!/usr/bin/env python3
"""The MBot team's wavefront frontier explorer, for a building with floors (2026-12-16).

Exploring is theirs (mbot_navigation/wavefront_frontier_explorer.py, the class this one extends): from the robot through the
mapped free space to every frontier cell, the clusters of those, the nearest one as nav2's next goal. Three things differ:

- How it is computed: theirs walks the map cell by cell in Python and converts the whole map again for every candidate, half
  of a stack's processor time; here it is done on the whole map at once.
- Holes: at 10 m the lidar's rays are 9 cm apart and leave single unknown cells between them. An unknown patch smaller than
  MBOT_HOLE_M2 (0.25) is no frontier: there is nothing to go and see.
- Rays without a return: slam_toolbox ignores them, so in an open hall the space they crossed stays unknown right up to the
  robot, whose nearest frontier is then always half a step away. They are handed to slam_toolbox (scan_clear) as ending just
  past its maximum range, which it takes as free that far and nothing at the end.

What nav2 is given to see (scan_nav, for its costmaps; Sight below):
- The lidar sees nothing nearer than 15 cm, and its front edge is 5 cm ahead of it: nose on a wall, the rays at the wall come back
  empty, as they do from an open hall. What it saw there before it came so near is remembered until a ray goes through it.
- The lidar's plane meets another robot only at its lidar, 7 cm across, and a chair at its legs. Something that narrow, standing
  by itself, is given a body round it.
A robot with nothing left to explore and no elevator at hand drives on to some place of its map.

Floors (MBOT_ELEVATORS, on by default where there are any): the building's elevators are ordinary ones, worked by buttons. Over
each button sticks a button adapter, a SwitchBot Bot: it presses the button when it is told to over Bluetooth, and comes off
again. A marker beside each tells a robot within a few meters, in sight, where it is. The robot uses what a robot there would have:

  button_tags    (std_msgs/String, JSON) the adapters it finds: where each and its doorway are from the robot, how many robots
                 wait on it; what became of a trigger; and, in a car with its doors open, the floor number on the door's jamb
  press_button   (std_msgs/String, JSON) {"seq":n,"id":"south_2_up"}: trigger an adapter
  scan           its lidar: whether the doors stand open, and what is in the way
  odom, cmd_vel  to drive in and out (nav2 plans to the landing; a car is no place on the floor's map)

It rides when its floor has nothing left to explore, or after MBOT_FLOOR_SECONDS on it when it meets an elevator: to the
landing beside the doors, press up or down, wait for the doors and for whoever comes out, in and to the side wall, press the
floor, wait for the doors to open on that number, out through the middle, and a new map (slam_toolbox reset): the floors lie over one another, one map would mix them."""
import importlib.util
import json
import math
import os
import random
from array import array

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.qos import QoSProfile, ReliabilityPolicy
from scipy import ndimage
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import Reset
from std_msgs.msg import String
from tf2_ros import TransformException

_path = os.path.join(get_package_prefix("mbot_navigation"), "lib", "mbot_navigation", "wavefront_frontier_explorer.py")
_spec = importlib.util.spec_from_file_location("wavefront_frontier_explorer", _path)
_theirs = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_theirs)

BLIND = 0.155          # m: the lidar's shortest range, and a little
BODY = 0.13            # m: what stands round another robot's lidar, or a chair's leg
HALF_WIDTH = 0.13      # m: half the robot's width and a finger
NOSE = 0.06            # m: its front edge ahead of base_footprint
EIGHT = np.ones((3, 3), dtype=bool)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Sight:
    """The scan as it is used: ranges by the angle from the robot's heading, what is too near to be seen put back."""
    def __init__(self):
        self.near = np.zeros((0, 3))        # x, y (odom), when: what it saw within half a meter

    def see(self, r, inc, pose, t):
        """r: ranges, ray i at i * inc from the heading, inf where nothing came back. Returns r with inf as 99, and the rays that
        came back empty because something stands too near."""
        n = len(r); x, y, yaw = pose; empty = ~np.isfinite(r); out = np.where(empty, 99.0, r); blind = np.zeros(n, dtype=bool)
        if len(self.near):
            dx, dy = self.near[:, 0] - x, self.near[:, 1] - y
            d = np.hypot(dx, dy); k = np.round(np.mod(np.arctan2(dy, dx) - yaw, 2 * math.pi) / inc).astype(int) % n
            hidden = empty[k] & (d < BLIND + 0.06) & (t - self.near[:, 2] < 60.0)
            for i in range(-4, 5):          # nearer, the same points lie further apart
                blind[(k[hidden] + i) % n] = True
            self.near = self.near[hidden]
            blind &= empty
        close = np.nonzero(~empty & (r < 0.45))[0]
        if len(close):
            a = yaw + close * inc
            self.near = np.vstack([self.near, np.column_stack([x + r[close] * np.cos(a), y + r[close] * np.sin(a), np.full(len(close), t)])])
        out[blind] = 0.11
        return out, blind

    @staticmethod
    def bodies(r, inc):
        """r with a body round everything narrow that stands by itself."""
        n = len(r); cut = np.nonzero(np.abs(r - np.roll(r, 1)) > 0.10)[0]       # a new thing begins at each of these
        out = r.copy()
        if len(cut) < 2:
            return out
        length = np.mod(np.roll(cut, -1) - cut, n)
        mid = (cut + length // 2) % n; last = (cut + length - 1) % n
        before, after = r[(cut - 1) % n], r[(last + 1) % n]
        for i in np.nonzero((r[mid] < 2.5) & (length * inc * r[mid] < 0.115) & (before > r[cut] + 0.1) & (after > r[last] + 0.1))[0]:
            c = float(r[mid[i]]) + 0.03; half = math.asin(min(1.0, BODY / max(c, BODY)))
            k = np.arange(-int(half / inc), int(half / inc) + 1); b = k * inc
            to = c * np.cos(b) - np.sqrt(np.maximum(0.0, BODY ** 2 - (c * np.sin(b)) ** 2))
            j = (cut[i] + (length[i] - 1) // 2 + k) % n
            out[j] = np.minimum(out[j], np.maximum(to, BLIND + 0.005))
        return out


class BuildingExplorer(_theirs.WavefrontFrontierExplorer):
    def __init__(self):
        super().__init__()
        self.elevators_on = os.environ.get("MBOT_ELEVATORS", "true").lower() != "false"
        self.floor_seconds = float(os.environ.get("MBOT_FLOOR_SECONDS", "180"))
        self.max_waiting = int(os.environ.get("MBOT_ELEVATOR_QUEUE", "4"))
        self.defaults = (self.min_frontier_distance, self.goal_clearance)
        self.rng = random.Random(self.get_namespace() + str(os.getpid()))
        self.grid = None; self.grid_of = None
        self.goal_handle = None; self.navigating = False; self.retry_at = None; self.nothing_left = 0
        self.ride = None; self.tags = {}; self.tags_at = -1e9; self.door = {}; self.landing = {}
        self.floor = None; self.floor_since = self.now(); self.next_ride = self.now() + min(45.0, self.floor_seconds)
        self.jamb = None; self.seq = 0; self.outcome = {}; self.points = None; self.scan_pose = None; self.rides = 0
        best = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.cmd = self.create_publisher(Twist, "cmd_vel", 10)
        self.press_pub = self.create_publisher(String, "press_button", 10)
        self.hole = float(os.environ.get("MBOT_HOLE_M2", "0.25"))
        self.clear_pub = self.create_publisher(LaserScan, "scan_clear", best)
        self.nav_pub = self.create_publisher(LaserScan, "scan_nav", best)
        self.sight = Sight()
        self.create_subscription(LaserScan, "scan", self.on_scan, best)
        self.create_subscription(String, "button_tags", self.on_tags, 10)
        self.reset_map = self.create_client(Reset, "slam_toolbox/reset")
        self.clears = [self.create_client(ClearEntireCostmap, f"{c}/clear_entirely_{c}") for c in ("global_costmap", "local_costmap")]
        self.stuck = 0; self.moved_at = (0.0, 0.0, self.now()); self.escape = None
        self.goal_clearance = 0.2; self.defaults = (self.min_frontier_distance, self.goal_clearance)   # theirs, 0.1, is in its own radius
        self.create_timer(0.1, self.step)
        self.create_timer(1.0, self.watch)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def say(self, text):
        self.get_logger().info("[ride] " + text)

    # ---------------------------------------------------------------------------------------------- exploring, as theirs
    def cells(self):
        if self.grid_of is not self.map:
            self.grid = np.asarray(self.map.data, dtype=np.int8).reshape(self.map.info.height, self.map.info.width)
            self.grid_of = self.map
        return self.grid

    def explore(self):
        if self.ride or self.escape or self.map is None:
            return
        self.retry_at = None
        occ = self.cells()
        gx, gy = self.get_robot_position_grid()
        if gx is not None and occ[gy, gx] != 0:
            r = max(1, int(round(0.5 / self.map.info.resolution)))
            y0, x0 = max(0, gy - r), max(0, gx - r)
            fy, fx = np.nonzero(occ[y0:gy + r + 1, x0:gx + r + 1] == 0)
            if len(fx):
                k = int(np.argmin((fx + x0 - gx) ** 2 + (fy + y0 - gy) ** 2))
                gx, gy = int(fx[k] + x0), int(fy[k] + y0)
        if gx is None or occ[gy, gx] != 0:
            self.started = False   # the next map starts it
            return
        labels, _ = ndimage.label(occ == 0)                                     # free space, side by side
        reach = labels == labels[gy, gx]
        unknown, n = ndimage.label(occ == -1)
        small = np.bincount(unknown.ravel()) < self.hole / self.map.info.resolution ** 2
        small[0] = True                                                         # (0: not unknown)
        reach &= ndimage.binary_dilation(~small[unknown], EIGHT)                # ... beside an unknown patch worth seeing
        ys, xs = np.nonzero(reach)
        res = self.map.info.resolution; o = self.map.info.origin.position
        wx, wy = xs * res + o.x, ys * res + o.y
        px, py = self.get_robot_position_world()
        d = np.hypot(wx - px, wy - py)
        ok = d >= self.min_frontier_distance
        n = int(self.goal_clearance / res)
        walls = ndimage.binary_dilation(occ == 100, np.ones((2 * n + 1, 2 * n + 1), dtype=bool)) if n else occ == 100
        inside = np.zeros_like(walls); inside[n:occ.shape[0] - n, n:occ.shape[1] - n] = True
        ok &= ~walls[ys, xs] & inside[ys, xs]
        for rx, ry in self.recent_goals:
            ok &= np.hypot(wx - rx, wy - ry) >= self.min_frontier_distance
        if not ok.any():
            # theirs stops here for good; a frontier shut off by other robots opens again when they have gone
            self.nothing_left += 1
            if len(xs):
                self.min_frontier_distance = max(0.1, self.min_frontier_distance * 0.8)
                self.goal_clearance = max(res, self.goal_clearance * 0.8)
            self.get_logger().info("No frontier to go to" if len(xs) else "No frontiers found: this floor is explored")
            return self.drive_on(occ, labels == labels[gy, gx], walls, px, py)
        wx, wy, d = wx[ok], wy[ok], d[ok]
        if self.stuck:
            # the nearest one did not work: another, any
            i = self.rng.randrange(len(wx)); self.recent_goals.append((float(wx[i]), float(wy[i])))
            self.nothing_left = 0
            return self.send_goal(float(wx[i]), float(wy[i]))
        best = None; left = np.ones(len(wx), dtype=bool)
        for i in range(len(wx)):
            if left[i]:
                near = left & (np.hypot(wx - wx[i], wy - wy[i]) <= self.frontier_cluster_distance)
                left &= ~near
                c = (float(wx[near].mean()), float(wy[near].mean()), float(d[near].mean()))
                best = c if best is None or c[2] < best[2] else best
        self.recent_goals.append(best[:2])
        self.nothing_left = 0
        self.send_goal(best[0], best[1])

    def drive_on(self, occ, free, walls, px, py):
        """Nothing to explore from here: to an elevator it passed, or to some place of the map it knows, and see again."""
        if self.elevators_on and self.landing and self.now() > self.next_ride and self.nothing_left > 2:
            x, y, yaw = self.rng.choice(list(self.landing.values()))
            self.next_ride = self.now() + 20.0
            return self.send_goal(x + 1.5 * math.cos(yaw), y + 1.5 * math.sin(yaw), wrap(yaw + math.pi))
        res = self.map.info.resolution; o = self.map.info.origin.position
        ys, xs = np.nonzero(free & ~walls)
        wx, wy = xs * res + o.x, ys * res + o.y
        far = np.hypot(wx - px, wy - py) > 1.5
        if not far.any():
            return self.get_out()           # hemmed in
        i = self.rng.choice(np.nonzero(far)[0])
        self.send_goal(float(wx[i]), float(wy[i]))

    def send_goal(self, x, y, yaw=None):
        if not self.nav_client.server_is_ready():
            self.retry_at = self.now() + 2.0
            return
        px, py = self.get_robot_position_world()
        yaw = math.atan2(y - py, x - px) if yaw is None else yaw
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x; goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0); goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.navigating = True
        ride = self.ride
        self.nav_client.send_goal_async(goal).add_done_callback(lambda f: self.accepted(f, ride))

    def accepted(self, future, ride):
        handle = future.result()
        if not handle or not handle.accepted:
            self.navigating = False
            if ride:
                ride["nav"] = "failed"
            else:
                self.retry_at = self.now() + 1.0   # theirs asks again at once, hundreds of times a minute, while nav2 starts
            return
        self.get_logger().info("Goal accepted")
        self.goal_handle = handle
        if ride is not self.ride:
            handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(lambda f: self.arrived(f, ride, handle))

    def arrived(self, future, ride, handle):
        if self.goal_handle is handle:
            self.goal_handle = None; self.navigating = False
        good = future.result().status == GoalStatus.STATUS_SUCCEEDED
        self.get_logger().info("Goal succeeded" if good else "Goal not reached")
        if ride:
            ride["nav"] = "done" if good else "failed"
        elif not self.ride and not self.escape:
            self.stuck = 0 if good else self.stuck + 1
            self.explore() if good else setattr(self, "retry_at", self.now() + 0.5)

    def watch(self):
        """Once a second: an explorer that waits is asked again; an elevator that is near may be taken."""
        t = self.now()
        if self.ride or self.escape:
            return
        if self.navigating:
            try:
                x, y, _ = self.pose()
                if math.hypot(x - self.moved_at[0], y - self.moved_at[1]) > 0.12:
                    self.moved_at = (x, y, t); self.stuck = 0
                elif t - self.moved_at[2] > 7.0:
                    return self.get_out()
            except TransformException:
                pass
        else:
            self.moved_at = (self.moved_at[0], self.moved_at[1], t)
        if self.elevators_on and t - self.tags_at < 1.2:
            if self.inside_car():
                return self.start_ride("in the car already")
            near = [g for g in self.tags.values() if g["kind"] == "landing"]
            if near and t > self.next_ride and (self.nothing_left > 1 or t - self.floor_since > self.floor_seconds):
                waiting = min(g["waiting"] for g in near)
                if waiting < self.max_waiting and self.rng.random() < 0.6 / (1 + waiting):
                    return self.start_ride("floor explored" if self.nothing_left > 1 else "elevator near")
                self.next_ride = t + self.rng.uniform(8.0, 25.0)
        if self.retry_at and t > self.retry_at and not self.navigating:
            self.explore()

    def get_out(self):
        """It stands where nav2 sees no way on (robots close by, its nose on something): drop the goal, back off a hand's width,
        half a meter where its lidar sees the most room (further each time that did not help), then somewhere else."""
        self.stuck += 1
        if self.goal_handle:
            self.goal_handle.cancel_goal_async()
        self.escape = {"since": self.now(), "began": self.now(), "yaw": None, "from": None, "back": None, "go": min(1.5, 0.3 + 0.2 * self.stuck)}

    def escape_step(self):
        e = self.escape; t = self.now() - e["since"]
        if self.points is None or t < 0.6:
            return
        x, y, yaw = self.pose()
        if e["back"] is None:
            e["back"] = (x, y)
        if e["back"] and e["yaw"] is None:
            if self.ahead() < 0.12 and self.behind() > 0.05 and t < 2.2 and math.hypot(x - e["back"][0], y - e["back"][1]) < 0.15:
                c = Twist(); c.linear.x = -0.15
                self.cmd.publish(c)
                return
            e["since"] = self.now() - 0.6; t = 0.6
        if e["yaw"] is None:
            a, r = self.points; ways = []
            for h in np.linspace(-math.pi, math.pi, 24, endpoint=False):
                px, py = r * np.cos(a - h), r * np.sin(a - h)
                m = (np.abs(py) < HALF_WIDTH + 0.03) & (px > 0.0)
                ways.append((min(1.5, float(px[m].min()) if m.any() else 9.0), self.rng.random(), h))
            ways.sort(reverse=True)
            e["yaw"] = wrap(yaw + self.rng.choice(ways[:5])[2]); e["from"] = (x, y)
        err = wrap(e["yaw"] - yaw); c = Twist()
        gone = math.hypot(x - e["from"][0], y - e["from"][1])
        free = self.ahead()
        if abs(err) > 0.2 and t < 5.0:
            c.angular.z = math.copysign(max(0.6, min(1.6, 2.5 * abs(err))), err)
        elif free > 0.08 and gone < e["go"] and t < 6.0 + 6.0 * e["go"]:
            c.linear.x = min(0.22, free); c.angular.z = 1.5 * err
        else:
            self.get_logger().info(f"got out: {math.hypot(x - e['back'][0], y - e['back'][1]):.2f} m in {self.now() - e['began']:.0f} s ({self.stuck}. time)")
            self.halt(); self.escape = None; self.navigating = False
            self.moved_at = (x, y, self.now()); self.retry_at = self.now() + 0.2
            return
        self.cmd.publish(c)

    # ---------------------------------------------------------------------------------------------- what the robot senses
    def pose(self, frame="odom"):
        q = self.tf_buffer.lookup_transform(frame, "base_footprint", rclpy.time.Time()).transform
        return q.translation.x, q.translation.y, 2.0 * math.atan2(q.rotation.z, q.rotation.w)

    def on_scan(self, m):
        r = np.asarray(m.ranges, dtype=np.float32); inc = m.angle_increment
        try:
            pose = self.pose()                 # where it stood for this scan: it may turn 15 degrees before the next
        except TransformException:
            return
        seen, blind = self.sight.see(r, inc, pose, self.now())      # (ray 0 looks ahead: lidar_link is turned half round)
        far = m.range_max - 0.05
        m.ranges = array("f", np.minimum(np.where(blind, BLIND + 0.005, self.sight.bodies(seen, inc)), far).astype(np.float32).tobytes())
        self.nav_pub.publish(m)
        if not self.ride or self.ride["phase"] in ("approach", "line_up", "call", "wait", "leave"):
            # (in a car there is nothing to map: slam_toolbox gets no scan of it, and none of the way in)
            m.ranges = array("f", np.where(blind, 0.0, np.minimum(seen, far)).astype(np.float32).tobytes())     # 0: not looked at
            self.clear_pub.publish(m)
        self.scan_pose = pose
        self.points = (m.angle_min + inc * np.arange(len(r)) + math.pi, seen)

    def on_tags(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        p = d.get("press")
        if p:
            self.outcome[p["seq"]] = p["result"]
        self.jamb = d.get("jamb")
        if not d.get("tags"):
            return
        self.tags = {g["id"]: g for g in d["tags"]}
        self.tags_at = self.now()
        try:
            x, y, yaw = self.pose()
            c, s = math.cos(yaw), math.sin(yaw)
            for g in d["tags"]:
                o = g["door"]
                self.door[g["bank"]] = (x + c * o["x"] - s * o["y"], y + s * o["x"] + c * o["y"], wrap(yaw + o["yaw"]), o["depth"])
                if g["kind"] == "landing" and not self.ride:
                    self.floor = g["floor"]
                    mx, my, ma = self.pose("map")
                    cm, sm = math.cos(ma), math.sin(ma)
                    self.landing[g["bank"]] = (mx + cm * o["x"] - sm * o["y"], my + sm * o["x"] + cm * o["y"], wrap(ma + o["yaw"]))
        except TransformException:
            pass

    def at_door(self, bank, pose=None):
        """The robot in the doorway's frame: how far in through the door (m, < 0 on the landing), how far to the side."""
        x, y, yaw = pose or self.pose()
        dx, dy, out, depth = self.door[bank]
        return (-((x - dx) * math.cos(out) + (y - dy) * math.sin(out)), -(x - dx) * math.sin(out) + (y - dy) * math.cos(out),
                wrap(yaw - out), depth)

    def inside_car(self):
        for bank in {g["bank"] for g in self.tags.values() if g["kind"] == "car"}:
            try:
                u, t, _, depth = self.at_door(bank)
            except TransformException:
                continue
            if 0.3 < u < depth and abs(t) < 0.95:
                return bank
        return None

    def ahead(self):
        """Free way ahead of its front edge, m."""
        if self.points is None:
            return 0.0
        a, r = self.points
        x, y = r * np.cos(a), r * np.sin(a)
        m = (np.abs(y) < HALF_WIDTH) & (x > 0.0)
        return float(x[m].min() - NOSE) if m.any() else 9.0

    def behind(self):
        """Free way behind its rear edge, m."""
        if self.points is None:
            return 0.0
        a, r = self.points
        x, y = r * np.cos(a), r * np.sin(a)
        m = (np.abs(y) < HALF_WIDTH) & (x < 0.0)
        return float(-x[m].max() - 0.126) if m.any() else 9.0

    def doors_open(self, bank):
        """Its lidar sees through the doorway: past the door's plane, across its middle."""
        if self.points is None:
            return False
        u, t, yaw, _ = self.at_door(bank, self.scan_pose)
        a, r = self.points
        seen = 0; n = 0
        for s in np.linspace(-0.4, 0.4, 9):
            du, dt = -u + (0.35 if u < 0 else -0.35), s - t        # a point just past the plane, from the robot
            b = wrap(math.atan2(dt, -du) - yaw)
            k = np.argmin(np.abs(np.angle(np.exp(1j * (a - b)))))
            n += 1; seen += r[k] > math.hypot(du, dt)
        return seen >= 0.6 * n

    def seen_at(self, bank):
        """What its lidar sees, in the doorway's frame: how far in, how far to the side (m)."""
        a, r = self.points
        x, y, yaw = self.scan_pose; dx, dy, out, _ = self.door[bank]
        m = r < 6.0
        px, py = x + r[m] * np.cos(a[m] + yaw) - dx, y + r[m] * np.sin(a[m] + yaw) - dy
        return -(px * math.cos(out) + py * math.sin(out)), -px * math.sin(out) + py * math.cos(out)

    def aisle_clear(self, bank):
        """Nobody in the doorway or the middle of the car: whoever wants out is out."""
        u, t = self.seen_at(bank)
        return not bool(((u > -0.5) & (u < 1.3) & (np.abs(t) < 0.42)).any())

    def place_in_car(self, bank, depth):
        """A free place along the side walls, the deepest first: the middle stays open for those who leave before it."""
        u, t = self.seen_at(bank)
        rows = np.arange(depth - 0.45, 0.75, -0.42)
        sides = [1.0, -1.0] if self.rng.random() < 0.5 else [-1.0, 1.0]
        for row in rows:
            for side in sides:
                if not (np.hypot(u - row, t - side * 0.66) < 0.16).any():
                    return float(row), side * 0.66
        return None

    # ------------------------------------------------------------------------------------------------------- the ride
    def start_ride(self, why):
        bank = self.inside_car()
        if not bank:
            near = [g for g in self.tags.values() if g["kind"] == "landing"]
            bank = min(near, key=lambda g: math.hypot(g["x"], g["y"]))["bank"]
        floors = [f for f in (1, 2, 3, 4) if f != self.floor]
        self.ride = {"bank": bank, "to": self.rng.choice(floors), "from": self.floor, "phase": "press_floor" if self.inside_car() else "approach",
                     "since": self.now(), "began": self.now(), "nav": None, "lane": self.rng.uniform(-0.32, 0.32), "tries": 0, 
                     "side": self.rng.choice((-1.0, 1.0)) * self.rng.uniform(0.85, 1.35), "delay": self.rng.uniform(0.0, 2.5)}
        if self.goal_handle:
            self.goal_handle.cancel_goal_async()
        self.say(f"{bank} {self.floor}->{self.ride['to']}: {why}")

    def phase(self, name):
        self.ride["phase"] = name; self.ride["since"] = self.now(); self.ride["tries"] = 0; self.ride["was"] = None; self.ride["sent"] = None

    def give_up(self, why):
        self.say(f"{self.ride['bank']}: gave up ({why})")
        self.halt()
        self.ride = None; self.started = True
        self.next_ride = self.now() + self.rng.uniform(40.0, 90.0)
        self.retry_at = self.now() + 1.0

    def halt(self):
        self.cmd.publish(Twist())

    def go(self, u, t, fast=0.3):
        """One step toward a point of the doorway's frame; its distance (m), and whether something stands in the way."""
        pu, pt, yaw, _ = self.at_door(self.ride["bank"])
        du, dt = u - pu, t - pt
        dist = math.hypot(du, dt)
        c = Twist(); blocked = False
        if dist > 0.06:
            err = wrap(math.atan2(dt, -du) - yaw)
            c.angular.z = max(-1.6, min(1.6, 2.5 * err))
            if abs(err) < 0.4:
                free = self.ahead()
                blocked = free < 0.07
                c.linear.x = 0.0 if blocked else max(0.05, min(fast, 1.2 * dist, 1.0 * free)) * math.cos(err)
        self.cmd.publish(c)
        return dist, blocked

    def pinned(self):
        """It wants to move and does not (wedged against another robot): a second of backing off, the way it came or the other."""
        r = self.ride; t = self.now(); x, y, yaw = self.pose()
        if r.get("wiggle", 0.0) > t:
            c = Twist(); c.linear.x = r["way"] * 0.15; c.angular.z = r["way"] * r["lane"]; self.cmd.publish(c)
            return True
        was = r.get("was")
        if not was or math.hypot(x - was[0], y - was[1]) > 0.02 or abs(wrap(yaw - was[2])) > 0.06:
            r["was"] = (x, y, yaw, t)
        elif t - was[3] > 2.5:
            r["way"] = -r.get("way", 1.0); r["wiggle"] = t + 1.0; r["was"] = None
        return False

    def face(self, out):
        """Turn to the door: from the landing toward it, from the car out of it."""
        u, t, yaw, _ = self.at_door(self.ride["bank"])
        err = wrap((math.atan2(-t, u) if not out else math.atan2(-t, u if u > 0 else 0.01)) - yaw)
        c = Twist(); c.angular.z = 0.0 if abs(err) < 0.08 else max(-1.5, min(1.5, 2.0 * err))
        self.cmd.publish(c)

    def press(self, adapter):
        """Triggers the adapter until its plunger went in: True; None while it tries; False when it cannot."""
        r = self.ride; t = self.now()
        if r.get("sent") and r["sent"][0] in self.outcome:
            got = self.outcome.pop(r["sent"][0]); r["sent"] = None
            if got == "pressed":
                return True
            r["again"] = t + (0.8 if got == "busy" else 1.2)
        if r.get("sent") and t - r["sent"][1] < 2.5:
            return None
        if t < r.get("again", 0.0):
            return None
        r["tries"] += 1
        if r["tries"] > 10:
            return False
        self.seq += 1; r["sent"] = (self.seq, t)
        self.press_pub.publish(String(data=json.dumps({"seq": self.seq, "id": adapter, "t": round(t, 2)})))
        return None

    def step(self):
        if not self.ride and not self.escape:
            return
        try:
            self.ride_step() if self.ride else self.escape_step()
        except (TransformException, KeyError):
            pass

    def ride_step(self):
        r = self.ride; bank = r["bank"]; t = self.now(); waited = t - r["since"]
        u, side, _, depth = self.at_door(bank)
        if r["phase"] in ("enter", "park", "leave", "line_up") and self.pinned():
            return
        if r["phase"] == "approach":
            if r["nav"] is None and not self.navigating and t > r.get("again", 0.0):
                x, y, out = self.landing[bank]
                gx = x + 1.15 * math.cos(out) - r["side"] * math.sin(out)
                gy = y + 1.15 * math.sin(out) + r["side"] * math.cos(out)
                r["nav"] = "sent"; r["goals"] = r.get("goals", 0) + 1
                self.send_goal(gx, gy, wrap(out + math.pi))
            near = math.hypot(u, side) < 2.2 and u < -0.15
            if r["nav"] == "done" or (near and (r["nav"] == "failed" or waited > 45.0)):
                if self.goal_handle:
                    self.goal_handle.cancel_goal_async()
                self.phase("line_up")
            elif r["nav"] == "failed":
                if r["goals"] >= 4:
                    return self.give_up("did not get to the landing")
                r["nav"] = None; r["again"] = t + 2.0; r["side"] = -r["side"]      # the other side of the doors, then
            elif waited > 90.0:
                return self.give_up("did not get to the landing")
        elif r["phase"] == "line_up":
            # a little out from the doors and beside them: where it sees into the doorway and is in nobody's way
            if self.navigating and waited < 2.0:
                return
            d, blocked = self.go(-1.15, r["side"])
            if d < 0.15 or (u < -0.75 and (blocked or waited > 12.0)):
                return self.phase("call")
            if waited > 20.0:
                return self.give_up("no place on the landing")
        elif r["phase"] == "call":
            if waited > 0.4 and self.doors_open(bank):         # no need to press: a car stands here
                return self.phase("wait")
            if t - r.get("open_at", -1e9) < 6.0:               # it is leaving: a press now would open its doors again
                return self.face(False)
            up = r["to"] > self.floor
            ok = self.press(f"{bank}_{self.floor}_{'up' if up else 'down'}")
            if ok is False:
                return self.give_up("no answer from the adapter")
            if ok:
                self.say(f"{bank} {self.floor}: called ({'up' if up else 'down'})")
                self.phase("wait")
            self.face(False)
        elif r["phase"] == "wait":
            self.face(False)
            if self.doors_open(bank):
                r["open_since"] = r.get("open_since") or t; r["open_at"] = t
                if not self.aisle_clear(bank):
                    r["clear_since"] = None
                elif not r.get("clear_since"):
                    r["clear_since"] = t
                elif t - r["open_since"] > 2.0 and t - r["clear_since"] > 1.0 + r["delay"]:     # first out, then in, one by one
                    r["lined"] = False; r["stuck"] = t; r["clear_since"] = None
                    return self.phase("enter")
            else:
                r["open_since"] = None
            if waited > 75.0:
                r["calls"] = r.get("calls", 0) + 1
                return self.give_up("no car came") if r["calls"] > 1 else self.phase("call")
        elif r["phase"] == "enter":
            if u < -0.4 and waited > 0.5 and not self.aisle_clear(bank):     # somebody was quicker, or comes out late
                self.halt(); r["delay"] = self.rng.uniform(0.0, 2.0)
                return self.phase("line_up")
            if not r.get("lined"):
                d, blocked = self.go(-0.62, r["lane"])
                r["lined"] = d < 0.12 or (u > -0.75 and abs(side - r["lane"]) < 0.2)
            else:
                d, blocked = self.go(0.75, r["lane"])
            if u > 0.6:
                r["place"] = self.place_in_car(bank, depth)
                if r["place"] is None:
                    self.say(f"{bank} {self.floor}: the car is full"); return self.phase("back_out")
                self.say(f"{bank} {self.floor}: in the car"); self.halt(); return self.phase("press_floor")
            r["stuck"] = r.get("stuck", t) if blocked else t
            if waited > 30.0 or t - r["stuck"] > 5.0 or (u < 0.0 and waited > 4.0 and not self.doors_open(bank)):
                return self.phase("back_out")
        elif r["phase"] == "park":
            if self.there(bank):
                return self.leave()
            row, wall = r["place"]
            if math.hypot(u - row, side - wall) > 0.35:
                pu, pt = self.seen_at(bank)
                if (np.hypot(pu - row, pt - wall) < 0.16).any():      # taken meanwhile
                    r["place"] = self.place_in_car(bank, depth) or r["place"]; row, wall = r["place"]
            # along the middle to its row, then to the wall
            d, blocked = self.go(row, wall) if abs(u - row) < 0.15 or r.get("turned") else self.go(row, max(-0.2, min(0.2, side)))
            r["turned"] = r.get("turned") or abs(u - row) < 0.15
            if (r["turned"] and (d < 0.1 or (blocked and abs(side) > 0.45))) or waited > 30.0:
                self.halt(); r["turned"] = False; r["parked"] = True
                return self.phase("ride")
        elif r["phase"] == "back_out":
            if u > 0.45 and waited > 8.0:
                return self.phase("press_floor")      # in after all
            c = Twist(); c.linear.x = -0.2            # the way it came, and out of the doorway
            self.cmd.publish(c)
            if u < -0.75 or (waited > 8.0 and u < 0.45):
                r["again"] = t; return self.phase("line_up") if r.get("entries", 0) < 2 and not r.update(entries=r.get("entries", 0) + 1) else self.give_up("no way in")
        elif r["phase"] == "press_floor":
            ok = self.press(f"{bank}_car_{r['to']}")
            if ok:
                self.say(f"{bank}: pressed {r['to']}")
                r["place"] = r.get("place") or self.place_in_car(bank, depth)
                return self.phase("ride" if r.get("parked") or r["place"] is None else "park")
            if ok is False:
                self.phase("press_floor")             # in the car there is nothing else to do
        elif r["phase"] == "ride":
            self.face(True)
            if self.there(bank):
                return self.leave()
            if waited > 120.0:
                return self.phase("press_floor")
        elif r["phase"] == "leave":
            # to the middle of the car, out through the middle of the doors, past those who wait beside them
            if u > 0.35 and abs(side) > 0.3 and not r.get("middle"):
                d, blocked = self.go(u, math.copysign(0.12, side))
            elif u > -0.5:
                r["middle"] = True
                d, blocked = self.go(-0.7, max(-0.25, min(0.25, side)))
            else:
                d, blocked = self.go(-1.85, max(-0.5, min(0.5, side)))
            if u < -0.9 and (d < 0.2 or blocked or waited > 15.0):
                return self.off()
            if u > 0.2 and waited > 8.0 and not self.doors_open(bank):
                # the doors closed on it: open them again, or, gone already, back to a side wall: from the middle of the car it
                # keeps in all who stand behind it
                r["to"] = self.floor; r["middle"] = False; r["parked"] = False; r["turned"] = False; r["place"] = None
                return self.phase("press_floor")
        if t - r["began"] > 420.0 and u < -0.3:
            self.give_up("too long")

    def there(self, bank):
        """The doors stand open on its floor: the number on the door's jamb."""
        return self.jamb == self.ride["to"] and self.now() - self.tags_at < 1.5 and self.doors_open(bank)

    def leave(self):
        if self.floor != self.ride["to"] or self.map is not None:
            self.reset_map.call_async(Reset.Request(pause_new_measurements=False))
            self.map = None; self.grid_of = None; self.landing = {}
            self.floor = self.ride["to"]; self.floor_since = self.now()
        self.phase("leave")

    def off(self):
        r = self.ride; self.halt()
        self.rides += 1
        self.say(f"{r['bank']} {r['from']}->{self.floor}: out on floor {self.floor} after {self.now() - r['began']:.0f} s (ride {self.rides})")
        for c in self.clears:
            if c.service_is_ready():
                c.call_async(ClearEntireCostmap.Request())
        self.ride = None
        self.min_frontier_distance, self.goal_clearance = self.defaults
        self.recent_goals.clear(); self.nothing_left = 0
        self.floor_since = self.now(); self.next_ride = self.now() + self.floor_seconds
        self.started = False        # the new map's first message starts it; the retry covers one that came already
        self.retry_at = self.now() + 4.0


def main():
    rclpy.init()
    node = BuildingExplorer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
