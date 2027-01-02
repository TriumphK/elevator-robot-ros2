# 发目标点；参数：x,y,yaw_deg ...
from common import *
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
c = start()
off = [float(v) for v in os.environ.get('MAPOFF', '0,0,0').split(',')] + [0]; oa = math.radians(off[2])
def truth():   # 车在地图坐标系里的真实位姿
    x, y, a, _ = c.pose(); return off[0] + x * math.cos(oa) - y * math.sin(oa), off[1] + x * math.sin(oa) + y * math.cos(oa), wrap(a + oa)
nav = ActionClient(c, NavigateToPose, '/navigate_to_pose')
t = time.time()
while not nav.wait_for_server(1.0) and time.time() - t < 180: pass
w0 = time.time()
while time.time() - w0 < 400:   # 三维定位第一次要算栅格
    try: c.est(); break
    except Exception: time.sleep(1)
print('等定位 %.0f s' % (time.time() - w0)); c.wait_sim(5)
if os.environ.get('INIT'):
    v = [float(k) for k in os.environ['INIT'].split(',')]; pub = c.create_publisher(PoseWithCovarianceStamped, '/initialpose_ori', 1); time.sleep(2)
    m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'; m.pose.pose.position.x, m.pose.pose.position.y = v[:2]; m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(math.radians(v[2]) / 2), math.cos(math.radians(v[2]) / 2)
    m.pose.covariance[0] = m.pose.covariance[7] = 0.25; m.pose.covariance[35] = 0.0685; pub.publish(m); c.wait_sim(5, 300)
try: print('定位', [round(v, 3) for v in c.est()], '真值', [round(v, 3) for v in truth()], flush=True)
except Exception as e: print('!! 没有 map->base_link', e)
S0, W0 = c.clk, time.time()
def goto(x, y, a, lim=180):
    g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'; g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
    g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
    for k in range(20):
        f = nav.send_goal_async(g); w = time.time()
        while not f.done() and time.time() - w < 10: time.sleep(0.02)
        if not f.done(): print('   发目标没有收到答复，重发', flush=True); continue
        h = f.result()
        if h.accepted: break
        time.sleep(3)
    r = h.get_result_async(); t0, w0 = c.clk, time.time(); p0 = c.pose(); L = 0
    while not r.done() and c.clk - t0 < lim and time.time() - w0 < 1200:
        time.sleep(0.1); p = c.pose(); L += math.hypot(p[0] - p0[0], p[1] - p0[1]); p0 = p
    ok = r.done() and r.result().status == 4
    if not r.done(): h.cancel_goal_async()
    p = truth(); e = c.est()
    print('goto(%.1f,%.1f,%.0f) ok=%s 仿真 %.0f s 实际 %.0f s 路程 %.1f 到位误差 %.3f m / %.1f° 定位误差 %.3f m / %.2f°' % (x, y, math.degrees(a), ok, c.clk - t0, time.time() - w0, L, math.hypot(p[0] - x, p[1] - y), math.degrees(abs(wrap(p[2] - a))), math.hypot(e[0] - p[0], e[1] - p[1]), math.degrees(abs(wrap(e[2] - p[2])))), flush=True)
    return ok
n = sum(goto(*[float(v) if k < 2 else math.radians(float(v)) for k, v in enumerate(a.split(','))]) for a in sys.argv[1:])
print('成功 %d / %d，全程实时率 %.2f' % (n, len(sys.argv) - 1, (c.clk - S0) / (time.time() - W0)))
os._exit(0)
