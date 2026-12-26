# 虚拟墙：绕过去；覆盖：点选一个方块，弓字形走完
import os, sys
exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'task.py')).read())
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from xju_interfaces.srv import KeepOutZone as K
nav = ActionClient(c, NavigateToPose, '/navigate_to_pose'); z = c.create_client(K, '/xju_zone'); cp = c.create_publisher(PointStamped, '/clicked_point', 10)
while not nav.wait_for_server(1.0): pass
z.wait_for_service(60); c.wait_sim(5); T = []; run = [True]
def rec():
    while run[0]: T.append(c.pose()[:2]); time.sleep(.05)
threading.Thread(target=rec, daemon=True).start()
def zone(pts=(), **k):
    r = K.Request(**k)
    for x, y in pts: p = PointStamped(); p.header.frame_id = 'map'; p.point.x, p.point.y = float(x), float(y); r.zone.append(p)
    f = z.call_async(r); t = time.time()
    while not f.done() and time.time() - t < 60: time.sleep(.05)
    print('  区域', k, list(pts), '->', f.result().success, f.result().id, f.result().message, flush=True); c.wait_sim(2); return f.result().id
def goto(x, y, a):
    g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'; g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y); g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
    for k in range(20):
        f = nav.send_goal_async(g)
        w = time.time()
        while not f.done() and time.time() - w < 10: time.sleep(.02)
        if not f.done(): print("   没有答复，重发", flush=True); continue
        if f.result().accepted: break
        time.sleep(3)
    r = f.result().get_result_async(); w0 = time.time()
    while not r.done() and time.time() - w0 < 600: time.sleep(.1)
    return r.done() and r.result().status == 4
def crossed(A):
    A = np.array(A); s = (A[:-1, 0] + 2) * (A[1:, 0] + 2) < 0; return bool((s & (np.abs(A[:-1, 1]) < 1.5)).any())
zone(((-2, -1.5), (-2, 1.5)), command=K.Request.ADD); n = len(T); print('去 (-4,0)', goto(-4, 0, math.pi), '穿过虚拟墙', crossed(T[n:])); os.system('timeout 30 import -window root $OUT/nav2_wall.png')
zone(command=K.Request.CLEAR); n = len(T); print('清除后回 (0,0)', goto(0, 0, 0), '穿过原来墙的位置', crossed(T[n:]))
call(type=1, command=0, path_name='ci_zone'); time.sleep(1)
for x, y in ((1, -1), (4, -1), (4, 1.5), (1, 1.5)): m = PointStamped(); m.header.frame_id = 'map'; m.point.x, m.point.y = float(x), float(y); cp.publish(m); time.sleep(1)
call(type=1, command=2); F = os.path.expanduser('~/xju_data/path/ci_zone'); L = np.array([[float(v) for v in l.split()] for l in open(F) if len(l.split()) == 3]); print('覆盖路径 %d 点 %.1f m' % (len(L), np.hypot(*np.diff(L[:, :2], axis=0).T).sum()))
n, t0 = len(T), c.clk; call(type=0, command=0, path_name='ci_zone'); r = wait(['Task success', 'Task failed'], 300); A = np.array(T[n:]); run[0] = False
gx, gy = np.meshgrid(np.arange(1, 4, .05), np.arange(-1, 1.5, .05)); hit = np.zeros(gx.shape, bool)
for x, y in A[::4]: hit |= np.hypot(gx - x, gy - y) < 0.2
print('覆盖', r, '仿真 %.0f s 扫过区域的 %.1f%%（按车宽 0.4 m）' % (c.clk - t0, hit.mean() * 100)); os._exit(0)
