#!/usr/bin/env python3
# 临时：记下每次进轿厢走的路线，电梯坐标系。打印成一行一个点
import math, os, subprocess, sys, rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from sensor_msgs.msg import LaserScan, PointCloud2
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import Twist, PoseArray
from std_msgs.msg import String, Bool
from ros_gz_interfaces.msg import Float32Array

class Track(Node):
    def __init__(self):
        super().__init__("track", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.stage = ""; self.cmd = (0.0, 0.0); self.last = 0.0; self.count = 0; self.door = 0.0; self.ctrl = ""; self.t0 = 0.0
        latched = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, "sim/odom", self.odom, qos_profile_sensor_data)
        self.create_subscription(Twist, "cmd_vel", lambda m: setattr(self, "cmd", (m.linear.x, m.angular.z)), 10)
        self.create_subscription(String, "elevator/stage", self.stage_cb, latched)
        self.create_subscription(String, "controller_selector", lambda m: setattr(self, "ctrl", m.data), latched)
        self.grid = {}; self.path = None; self.map_odom = (0.0, 0.0, 0.0); self.here = None; self.true = None; self.still = None; self.dumped = 0
        one = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "local_costmap/costmap", self.local, one)
        self.marks = None; self.marks_time = 0.0; self.frozen = False; self.seen = {}
        for topic, kind in (("scan", LaserScan), ("scan_back", LaserScan), ("scan_around", LaserScan), ("obstacle_points", PointCloud2)):
            self.create_subscription(kind, topic, lambda m, k=topic: self.seen.__setitem__(k, (self.seen.get(k, (0,))[0] + 1, self.now() - m.header.stamp.sec - m.header.stamp.nanosec*1e-9, m.header.frame_id, self.now(), len(m.data) if hasattr(m, "data") else sum(1 for r in m.ranges if not math.isnan(r)))), qos_profile_sensor_data)
        self.create_subscription(Path, "plan", lambda m: setattr(self, "path", m), 5)
        self.create_subscription(TFMessage, "tf", self.tf, 50)
        self.people = []; self.create_subscription(PoseArray, "elevator_sim/people", lambda m: setattr(self, "people", [(8.0 - p.position.x, -p.position.y, p.position.z) for p in m.poses]), 10)
        self.create_subscription(Odometry, "odom", lambda m: setattr(self, "here", (m.pose.pose.position.x, m.pose.pose.position.y, self.yaw(m.pose.pose.orientation))), qos_profile_sensor_data)
        self.height = 0.0; self.create_subscription(Float32Array, "elevator_sim/state", self.lift, 10)
    def lift(self, m): # 人只看轿厢停的那一层
        self.door = m.data[2]; self.height = m.data[0]
    @staticmethod
    def yaw(q): return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
    def tf(self, m):
        for t in m.transforms:
            if t.child_frame_id == "odom" and t.header.frame_id == "map":
                self.map_odom = (t.transform.translation.x, t.transform.translation.y, self.yaw(t.transform.rotation))
    # 局部代价地图里的障碍好几秒一点都没有变，就是没有新的激光进去：真的激光总有一点抖动
    def local(self, m):
        self.grid["local"] = m; r = m.info.resolution; w = m.info.width
        a, b = round(m.info.origin.position.x/r), round(m.info.origin.position.y/r)
        marks = frozenset((a + i % w, b + i // w) for i, v in enumerate(m.data) if v >= 100)
        t = self.now()
        if marks != self.marks:
            if self.frozen: print(f"TRACK 局部代价地图又变了, 停了 {t-self.marks_time:.1f} s, 现在 {t:.1f} 阶段 {self.stage}", flush=True)
            self.marks = marks; self.marks_time = t; self.frozen = False
        elif not self.frozen and t - self.marks_time > 4.0:
            self.frozen = True; print(f"TRACK 局部代价地图 {self.marks_time:.1f} 以后没有变过, 现在 {t:.1f} 阶段 {self.stage}, 障碍 {len(marks)} 格, 话题 " + "; ".join(f"{k} {v[0]} 条 晚 {v[1]:.2f} s 隔 {t-v[3]:.1f} s {v[2]} {v[4]}" for k, v in self.seen.items()), flush=True)
    def ask(self):
        for c in ("pgrep -af 'controller_server|planner_server'", "gdb -p $(pgrep -f 'lib/nav2_controller/controller_server' | head -1) -batch -ex 'set pagination off' -ex 'thread apply all bt 16' 2>/dev/null | grep -E '^Thread|^#' | cut -c1-190"):
            print("TRACK 诊断 " + c[:60], flush=True)
            for l in subprocess.run(c, shell=True, capture_output=True, text=True, timeout=120).stdout.splitlines()[:260]: print("TRACK DIAG " + l, flush=True)
    # 卡住时把局部代价地图画出来，电梯坐标系：上面是大厅，下面是轿厢，左边是 y 正
    def dump(self, t):
        g = self.grid.get("local")
        if g is None or self.here is None or self.true is None: return
        ex, ey, ea = self.true; ox, oy, oa = self.here; d = oa - ea; c, s = math.cos(d), math.sin(d)
        def to_odom(x, y): return ox + c*(x-ex) - s*(y-ey), oy + s*(x-ex) + c*(y-ey)
        def to_lift(x, y): return ex + c*(x-ox) + s*(y-oy), ey - s*(x-ox) + c*(y-oy)
        r = g.info.resolution; gx, gy = g.info.origin.position.x, g.info.origin.position.y; w, h = g.info.width, g.info.height
        rows = {}
        for i in range(66):
            x = 2.4 - 0.05*i; row = []
            for j in range(43):
                a, b = to_odom(x, 1.05 - 0.05*j); u, v = int((a-gx)/r), int((b-gy)/r)
                k = g.data[v*w+u] if 0 <= u < w and 0 <= v < h else -1
                row.append("?" if k < 0 else "#" if k >= 100 else "@" if k == 99 else "+" if k >= 70 else "-" if k >= 40 else "." if k > 0 else " ")
            rows[i] = row
        def put(x, y, k):
            i, j = round((2.4-x)/0.05), round((1.05-y)/0.05)
            if 0 <= i < 66 and 0 <= j < 43: rows[i][j] = k
        if self.path:
            mx, my, ma = self.map_odom
            for q in self.path.poses:
                dx, dy = q.pose.position.x-mx, q.pose.position.y-my
                put(*to_lift(math.cos(ma)*dx+math.sin(ma)*dy, -math.sin(ma)*dx+math.cos(ma)*dy), "o")
        for k in range(8): put(ex + 0.05*k*math.cos(ea), ey + 0.05*k*math.sin(ea), "R" if k else "B")
        age = t - (g.header.stamp.sec + g.header.stamp.nanosec*1e-9)
        print(f"TRACK MAP {self.stage} {t-self.t0:.1f} 地图 {age:.1f} s 以前的, B 是 base_link, o 是路径", flush=True)
        for i in range(66): print(f"TRACK {2.4-0.05*i:5.2f} |{''.join(rows[i])}|", flush=True)
        print("TRACK 话题 " + "; ".join(f"{k} {v[0]} 条 晚 {v[1]:.2f} s 隔 {t-v[3]:.1f} s {v[2]} {v[4]}" for k, v in self.seen.items()), flush=True)
        if os.environ.get("DIAG") and self.dumped == 1: self.ask()
    def now(self): return self.get_clock().now().nanoseconds * 1e-9
    def stage_cb(self, m):
        self.stage = m.data
        if m.data in ("GO_WAITING", "ENTERING", "STEP_OUT", "LOOK", "YIELD_EXIT", "EXITING", "WAIT_FLOOR", "YIELD_ENTER", "RIDING", "PRESS", "WAIT_DOOR"): self.count += 1; self.t0 = self.now(); print(f"TRACK == {m.data} {self.t0:.1f}", flush=True)
    def odom(self, m):
        t = self.now()
        far = self.stage == "GO_WAITING"
        if self.stage not in ("ENTERING", "STEP_OUT", "LOOK", "GO_WAITING", "WAIT_FLOOR", "GO_PANEL", "YIELD_EXIT", "EXITING", "YIELD_ENTER", "RIDING", "PRESS", "WAIT_DOOR") or t - self.last < (1.0 if far else 0.4): return
        if self.stage in ("WAIT_FLOOR", "RIDING") and t - self.t0 > 14: return
        self.last = t; p = m.pose.pose
        yaw = math.atan2(2*(p.orientation.w*p.orientation.z), 1-2*p.orientation.z**2)
        x, y = 8.0 - p.position.x, -p.position.y
        if x > 5: return
        a = math.degrees(math.atan2(math.sin(yaw - math.pi), math.cos(yaw - math.pi)))
        self.true = (x, y, math.radians(a))
        moving = abs(m.twist.twist.linear.x) > 0.07 or abs(m.twist.twist.angular.z) > 0.25
        if self.stage != "ENTERING" or moving or not 0.8 < x < 2.4: self.still = None
        elif self.still is None: self.still = t
        if self.stage != "ENTERING": self.dumped = 0
        if self.still is not None and t - self.still > 1.5 + 4.0 * self.dumped and self.dumped < 3: self.dumped += 1; self.dump(t)
        print(f"TRACK {self.stage[:5]} {t-self.t0:5.1f} x={x:5.2f} y={y:5.2f} yaw={a:6.1f} v={m.twist.twist.linear.x:5.2f} w={m.twist.twist.angular.z:5.2f} cmd=({self.cmd[0]:5.2f},{self.cmd[1]:5.2f}) door={self.door:.1f} {self.ctrl} 人" + "".join(f" ({a:.2f} {b:.2f})" for a, b, c in self.people if abs(c - self.height) < 1.5 and abs(a) < 2.6 and abs(b) < 2.0), flush=True)
rclpy.init(); n = Track()
try: rclpy.spin(n)
except BaseException: pass
