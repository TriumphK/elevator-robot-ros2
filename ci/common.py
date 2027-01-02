import math, sys, time, threading, os
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped, PointStamped
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from sensor_msgs.msg import LaserScan, PointCloud2, Image, Imu, Range, CameraInfo, JointState
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
OUT = os.environ.get('OUT', '/tmp/out')
os.makedirs(OUT, exist_ok=True)

def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

class C(Node):
    def __init__(self, name='checker'):
        super().__init__(name, parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.last = {}
        self.n = {}
        self.first = {}
        self.clk = None
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.sub(Odometry, '/odom')
        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self)
        self.vel = self.create_publisher(Twist, '/cmd_vel', 5)
        self.th = threading.Thread(target=lambda: rclpy.spin(self), daemon=True)
        self.th.start()

    def on_clock(self, m):
        self.clk = m.clock.sec + m.clock.nanosec * 1e-9

    def sub(self, t, name, qos=qos_profile_sensor_data):
        def cb(m):
            self.last[name] = m
            self.n[name] = self.n.get(name, 0) + 1
            self.first.setdefault(name, self.clk)
        self.create_subscription(t, name, cb, qos)

    def pose(self):
        p = self.last['/odom'].pose.pose
        return p.position.x, p.position.y, yaw(p.orientation), p.position.z

    def est(self, a='map', b='base_link'):
        t = self.buf.lookup_transform(a, b, rclpy.time.Time()).transform
        return t.translation.x, t.translation.y, yaw(t.rotation)

    def wait_sim(self, sec, wall=600):
        t0, w0 = self.clk, time.time()
        while self.clk is None or t0 is None or self.clk - t0 < sec:
            if t0 is None:
                t0 = self.clk
            if time.time() - w0 > wall:
                return False
            time.sleep(0.02)
        return True

    def drive(self, v, w, sec, wall=300):
        t0, w0 = self.clk, time.time()
        m = Twist()
        m.linear.x, m.angular.z = float(v), float(w)
        while self.clk - t0 < sec and time.time() - w0 < wall:
            self.vel.publish(m)
            time.sleep(0.02)

    def stop(self):
        for _ in range(5):
            self.vel.publish(Twist())
            time.sleep(0.05)

def start(wait=180, need='/odom'):
    rclpy.init()
    c = C()
    t = time.time()
    while (c.clk is None or need not in c.last) and time.time() - t < wait:
        time.sleep(0.2)
    print('sim clock', c.clk, 'first odom after %.0f s' % (time.time() - t), flush=True)
    if need not in c.last:
        print('!! no', need)
        for n, t in c.get_topic_names_and_types():
            print('   ', n, t)
        os._exit(1)
    return c

def load_map(yaml_file):
    import yaml
    y = yaml.safe_load(open(yaml_file))
    b = open(os.path.join(os.path.dirname(yaml_file), y['image']), 'rb').read()
    i, tok = 0, []
    while len(tok) < 4:
        while b[i:i + 1].isspace():
            i += 1
        if b[i:i + 1] == b'#':
            while b[i:i + 1] != b'\n':
                i += 1
            continue
        j = i
        while not b[j:j + 1].isspace():
            j += 1
        tok.append(b[i:j])
        i = j
    w, h = int(tok[1]), int(tok[2])
    g = np.frombuffer(b[i + 1:i + 1 + w * h], np.uint8).reshape(h, w)[::-1]
    return g, y['resolution'], y['origin']

def wall_match(c, mapfile, off=(0, 0), tol=2):
    """激光点落在地图墙上（容差 tol 格）的比例"""
    g, r, o = load_map(mapfile)
    occ = g < 100
    k = occ.copy()
    for _ in range(tol):
        k[1:] |= k[:-1]; k[:-1] |= k[1:]; k[:, 1:] |= k[:, :-1]; k[:, :-1] |= k[:, 1:]
    s = c.last['/scan']
    x, y, a, _ = c.pose()
    t = c.buf.lookup_transform('base_link', s.header.frame_id, rclpy.time.Time()).transform
    lx, ly = x + t.translation.x * math.cos(a) - t.translation.y * math.sin(a), y + t.translation.x * math.sin(a) + t.translation.y * math.cos(a)
    R = np.array(s.ranges)
    th = a + yaw(t.rotation) + s.angle_min + np.arange(len(R)) * s.angle_increment
    ok = np.isfinite(R) & (R > s.range_min) & (R < s.range_max)
    px, py = lx + R[ok] * np.cos(th[ok]) + off[0], ly + R[ok] * np.sin(th[ok]) + off[1]
    i, j = ((px - o[0]) / r).astype(int), ((py - o[1]) / r).astype(int)
    m = (i >= 0) & (j >= 0) & (i < g.shape[1]) & (j < g.shape[0])
    return k[j[m], i[m]].mean() if m.any() else 0.0, int(ok.sum())

def save_image(m, name):
    from PIL import Image as I
    a = np.frombuffer(bytes(m.data), np.uint8)
    if m.encoding in ('rgb8', 'bgr8'):
        a = a.reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        if m.encoding == 'bgr8':
            a = a[:, :, ::-1]
    elif m.encoding == '32FC1':
        d = np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.width)
        d = np.where(np.isfinite(d), d, 0)
        a = np.clip(d / 5.0 * 255, 0, 255).astype(np.uint8)
    else:
        print('encoding', m.encoding)
        return
    I.fromarray(a.copy()).save(os.path.join(OUT, name))

def cloud(m):
    off = {f.name: f.offset for f in m.fields}
    d = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step)
    g = lambda k: d[:, off[k]:off[k] + 4].copy().view(np.float32)[:, 0]
    p = np.c_[g('x'), g('y'), g('z')]
    return p[np.isfinite(p).all(1)], off
