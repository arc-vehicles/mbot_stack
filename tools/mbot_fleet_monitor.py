"""Watches many MBots under their stacks (2026-12-16): ROBOTS=101,102,... For each robot, every PERIOD s: the map its
slam_toolbox has built (known area), the true path (VehicleLocation), contacts (VehicleContact) and the scan rate. Prints
one fleet line per period and a per-robot table at the end. SECONDS, PERIOD."""
import json, math, os, statistics, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

IDS = os.environ["ROBOTS"].split(",")
SECONDS = float(os.environ.get("SECONDS", "600")); PERIOD = float(os.environ.get("PERIOD", "60"))


class Robot:
    def __init__(self, rid):
        self.rid = rid; self.area = 0.0; self.map_msgs = 0; self.path = 0.0; self.last = None
        self.contacts = []; self.scans = 0; self.scans0 = 0; self.path0 = 0.0; self.first_map = None


class Mon(Node):
    def __init__(self):
        super().__init__("mbot_monitor_many")
        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        best = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)
        self.t0 = time.time(); self.r = {i: Robot(i) for i in IDS}
        for i, r in self.r.items():
            self.create_subscription(OccupancyGrid, f"/mbot_{i}/map", lambda m, r=r: self.on_map(r, m), latched)
            self.create_subscription(PoseStamped, f"/VehicleLocation_{i}", lambda m, r=r: self.on_pose(r, m), best)
            self.create_subscription(String, f"/VehicleContact_{i}", lambda m, r=r: r.contacts.append(m.data), best)
            self.create_subscription(LaserScan, f"/mbot_{i}/scan", lambda m, r=r: setattr(r, "scans", r.scans + 1), best)

    def on_map(self, r, m):
        d = np.frombuffer(bytes(memoryview(m.data)), dtype=np.int8) if not isinstance(m.data, np.ndarray) else m.data
        r.area = float(np.count_nonzero(d >= 0)) * m.info.resolution ** 2; r.map_msgs += 1
        if r.first_map is None:
            r.first_map = time.time() - self.t0

    def on_pose(self, r, m):
        p = (m.pose.position.x, m.pose.position.y)
        if r.last is not None:
            r.path += math.hypot(p[0] - r.last[0], p[1] - r.last[1])
        r.last = p


def main():
    rclpy.init(); n = Mon(); nxt = n.t0 + PERIOD
    print(f"monitoring {len(IDS)} robots for {SECONDS:.0f} s", flush=True)
    while time.time() - n.t0 < SECONDS:
        rclpy.spin_once(n, timeout_sec=0.05)
        if time.time() >= nxt:
            rs = list(n.r.values()); el = time.time() - n.t0
            areas = [r.area for r in rs]; hz = [(r.scans - r.scans0) / PERIOD for r in rs]
            moving = sum(1 for r in rs if r.path - r.path0 > 0.2)
            print(f"t={el:4.0f}s maps {sum(1 for r in rs if r.map_msgs)}/{len(rs)}; known m2 median "
                  f"{statistics.median(areas):5.0f} min {min(areas):5.0f} max {max(areas):5.0f}; moving {moving}/{len(rs)}; "
                  f"path sum {sum(r.path for r in rs):6.1f} m; contacts {sum(len(r.contacts) for r in rs)}; scan Hz min "
                  f"{min(hz):3.1f} median {statistics.median(hz):3.1f}", flush=True)
            for r in rs:
                r.scans0 = r.scans; r.path0 = r.path
            nxt += PERIOD
    print("ROBOT  known_m2  path_m  contacts  first_map_s", flush=True)
    for r in n.r.values():
        fm = f"{r.first_map:5.0f}" if r.first_map is not None else "  none"
        print(f"{r.rid}   {r.area:7.1f}  {r.path:6.1f}  {len(r.contacts):8d}  {fm}", flush=True)
    others = [c for r in n.r.values() for c in r.contacts]
    kinds = {}
    for c in others:
        try:
            w = json.loads(c).get("what", "?")
        except ValueError:
            w = "?"
        k = "robot" if "FleetRobotPawn" in w else w.split("/")[0].rstrip("0123456789_")
        kinds[k] = kinds.get(k, 0) + 1
    print("CONTACT KINDS", json.dumps(dict(sorted(kinds.items(), key=lambda x: -x[1]))), flush=True)
    print("CONTACTS", json.dumps(others[-6:]), flush=True)
    n.destroy_node(); rclpy.shutdown()


main()
