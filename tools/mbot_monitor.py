"""Watches one MBot under its stack (2026-12-15): every PERIOD s the map slam_toolbox has built (known area), the true
path (VehicleLocation), contacts (VehicleContact), cmd_vel and scan rates. MBOT_ID=101, SECONDS, PERIOD."""
import json, math, os, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

RID = os.environ.get("MBOT_ID", "101"); NS = f"mbot_{RID}"
SECONDS = float(os.environ.get("SECONDS", "600")); PERIOD = float(os.environ.get("PERIOD", "30"))


class Mon(Node):
    def __init__(self):
        super().__init__("mbot_monitor")
        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        best = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)
        self.map = None; self.pose = None; self.path = 0.0; self.last = None
        self.contacts = []; self.cmds = 0; self.scans = 0; self.moving_cmds = 0
        self.create_subscription(OccupancyGrid, f"/{NS}/map", self.on_map, latched)
        self.create_subscription(PoseStamped, f"/VehicleLocation_{RID}", self.on_pose, best)
        self.create_subscription(String, f"/VehicleContact_{RID}", lambda m: self.contacts.append(json.loads(m.data)), best)
        self.create_subscription(Twist, f"/{NS}/cmd_vel", self.on_cmd, best)
        self.create_subscription(LaserScan, f"/{NS}/scan", lambda m: setattr(self, "scans", self.scans + 1), best)

    def on_map(self, m):
        self.map = m

    def on_pose(self, m):
        p = (m.pose.position.x, m.pose.position.y)
        if self.last is not None:
            self.path += math.hypot(p[0] - self.last[0], p[1] - self.last[1])
        self.last = p; self.pose = m

    def on_cmd(self, m):
        self.cmds += 1
        if abs(m.linear.x) > 1e-3 or abs(m.angular.z) > 1e-3:
            self.moving_cmds += 1

    def known(self):
        if self.map is None:
            return 0.0, 0.0, None
        d = np.array(self.map.data, dtype=np.int16)
        r = self.map.info.resolution
        return (np.count_nonzero(d >= 0) * r * r, np.count_nonzero(d > 50) * r * r,
                (self.map.info.width, self.map.info.height, r))


def main():
    rclpy.init(); n = Mon(); t0 = time.time(); nxt = t0 + PERIOD; c0 = s0 = 0
    print(f"monitoring {NS} for {SECONDS:.0f} s", flush=True)
    while time.time() - t0 < SECONDS:
        rclpy.spin_once(n, timeout_sec=0.1)
        if time.time() >= nxt:
            k, occ, dims = n.known(); el = time.time() - t0
            p = n.pose.pose.position if n.pose else None
            print(f"t={el:5.0f}s map known {k:6.1f} m2 (occupied {occ:5.1f}) grid {dims}; robot "
                  f"{(round(p.x, 2), round(p.y, 2)) if p else None} path {n.path:6.1f} m; contacts {len(n.contacts)}; "
                  f"cmd_vel {(n.cmds - c0) / PERIOD:4.1f} Hz ({n.moving_cmds} moving); scan {(n.scans - s0) / PERIOD:3.1f} Hz",
                  flush=True)
            c0, s0 = n.cmds, n.scans; nxt += PERIOD
    print("CONTACTS", json.dumps(n.contacts[-5:]), flush=True)
    n.destroy_node(); rclpy.shutdown()


main()
