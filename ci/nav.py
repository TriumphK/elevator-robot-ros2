# 发目标点；参数：x,y,yaw_deg ...
from common import *
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
c = start()
off = tuple(float(v) for v in os.environ.get('MAPOFF', '0,0').split(','))
nav = ActionClient(c, NavigateToPose, '/navigate_to_pose')
t = time.time()
while not nav.wait_for_server(1.0) and time.time() - t < 180: pass
c.wait_sim(5)
try: print('定位', [round(v, 3) for v in c.est()], '真值', [round(v, 3) for v in c.pose()[:3]], flush=True)
except Exception as e: print('!! 没有 map->base_link', e)
def goto(x, y, a, lim=180):
    g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'; g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
    g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
    for k in range(20):
        f = nav.send_goal_async(g)
        while not f.done(): time.sleep(0.02)
        h = f.result()
        if h.accepted: break
        time.sleep(3)
    r = h.get_result_async(); t0, w0 = c.clk, time.time(); p0 = c.pose(); L = 0
    while not r.done() and c.clk - t0 < lim and time.time() - w0 < 1200:
        time.sleep(0.1); p = c.pose(); L += math.hypot(p[0] - p0[0], p[1] - p0[1]); p0 = p
    ok = r.done() and r.result().status == 4
    if not r.done(): h.cancel_goal_async()
    p = c.pose(); e = c.est()
    print('goto(%.1f,%.1f,%.0f) ok=%s 仿真 %.0f s 实际 %.0f s 路程 %.1f 到位误差 %.3f m / %.1f° 定位误差 %.3f m / %.2f°' % (x, y, math.degrees(a), ok, c.clk - t0, time.time() - w0, L, math.hypot(p[0] + off[0] - x, p[1] + off[1] - y), math.degrees(abs(wrap(p[2] - a))), math.hypot(e[0] - p[0] - off[0], e[1] - p[1] - off[1]), math.degrees(abs(wrap(e[2] - p[2])))), flush=True)
    return ok
n = sum(goto(*[float(v) if k < 2 else math.radians(float(v)) for k, v in enumerate(a.split(','))]) for a in sys.argv[1:])
print('成功 %d / %d' % (n, len(sys.argv) - 1))
os._exit(0)
