# 沿车道行驶：给初始位姿、加载车道、发 /traffic_goal
import os, sys
exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'task.py')).read())
from action_msgs.msg import GoalStatusArray
off = [float(v) for v in os.environ.get('MAPOFF', '0,0,0').split(',')]; oa = math.radians(off[2])
def truth():
    x, y, a, _ = c.pose(); return off[0] + x * math.cos(oa) - y * math.sin(oa), off[1] + x * math.sin(oa) + y * math.cos(oa)
v = [float(k) for k in os.environ['INIT'].split(',')]; ip = c.create_publisher(PoseWithCovarianceStamped, '/initialpose_ori', 1); tg = c.create_publisher(PoseStamped, '/traffic_goal', 1); P = []
c.create_subscription(Path, '/traffic_route_points', lambda m: P.append([(round(p.pose.position.x, 1), round(p.pose.position.y, 1)) for p in m.poses]), LATCH)
c.sub(OccupancyGrid, '/map', LATCH); w0 = time.time()
while '/map' not in c.last and time.time() - w0 < 200: time.sleep(.5)
c.wait_sim(5, 300); m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'; m.pose.pose.position.x, m.pose.pose.position.y = v[:2]; m.pose.pose.orientation.w = 1.0
m.pose.covariance[0] = m.pose.covariance[7] = 0.25; m.pose.covariance[35] = 0.0685; ip.publish(m); c.wait_sim(12, 400)
print('定位', [round(k, 3) for k in c.est()], '真值', [round(k, 3) for k in truth()], flush=True); call(type=2, map='traffic')
for a in sys.argv[1:]:
    x, y, t = [float(k) for k in a.split(',')]; g = PoseStamped(); g.header.frame_id = 'map'; g.pose.position.x, g.pose.position.y = x, y; g.pose.orientation.z, g.pose.orientation.w = math.sin(math.radians(t) / 2), math.cos(math.radians(t) / 2)
    n, t0 = len(P), c.clk
    for k in range(10):
        tg.publish(g); r = wait(['Run', 'Task'], 15)
        if r: break
    r = r if r and 'Task' in r else wait(['Task success', 'Task failed'], 260); p = truth(); print('车道目标', a, '路点', P[-1] if len(P) > n else None, '结果', r, '仿真 %.0f s 到位误差 %.2f m' % (c.clk - t0, math.hypot(p[0] - x, p[1] - y)), flush=True)
os._exit(0)
