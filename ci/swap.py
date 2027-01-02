# 运行中换局部规划、全局规划：看是不是真的换了（TEB 走的时候发 /teb_poses，MPPI 发 /trajectories），每种走一趟
from common import *
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseArray
from visualization_msgs.msg import MarkerArray
c = start(); S = {k: c.create_publisher(String, k + '_selector', LATCH) for k in ('controller', 'planner')}
c.sub(PoseArray, '/teb_poses', 10); c.sub(MarkerArray, '/trajectories', 10)
nav = ActionClient(c, NavigateToPose, '/navigate_to_pose'); nav.wait_for_server(180); w = time.time()
while time.time() - w < 200:
    try: c.est(); break
    except Exception: time.sleep(1)
c.wait_sim(5); G = [(4, 6, 90), (0, 0, 0)]; bad = 0
def goto(x, y, a, half=None):
    g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'; g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y); g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(math.radians(a) / 2), math.cos(math.radians(a) / 2)
    f = nav.send_goal_async(g)
    while not f.done(): time.sleep(0.02)
    r = f.result().get_result_async(); t0 = c.clk
    while not r.done() and c.clk - t0 < 120:
        time.sleep(0.05)
        if half and c.clk - t0 > 4: half(); half = None
    return r.done() and r.result().status == 4, c.clk - t0
for k, (ctl, pln, want) in enumerate([(None, None, 'teb'), ('mppi', None, 'mppi'), ('rpp', 'theta_star', 'rpp'), ('FollowPath', 'smac_2d', 'teb'), ('mppi', 'GridBased', 'mppi')]):
    if ctl: S['controller'].publish(String(data=ctl))
    if pln: S['planner'].publish(String(data=pln))
    c.wait_sim(1); a = dict(c.n); ok, t = goto(*G[k % 2]); d = {n: c.n.get(n, 0) - a.get(n, 0) for n in ('/teb_poses', '/trajectories')}
    got = 'teb' if d['/teb_poses'] > 20 else 'mppi' if d['/trajectories'] > 20 else 'rpp'; bad += not ok or got != want
    print('换成 %s %s：到了=%s %.0f s，实际在用 %s，应该是 %s %s' % (ctl, pln, ok, t, got, want, d), flush=True)
# 走到一半，用说明里写的命令换
import subprocess
pub = None; mid = {}
def half():
    global pub; pub = subprocess.Popen(['ros2', 'topic', 'pub', '-r', '1', '--qos-durability', 'transient_local', '/controller_selector', 'std_msgs/msg/String', '{data: FollowPath}'], stdout=subprocess.DEVNULL); w = c.clk
    while c.clk - w < 3: time.sleep(0.05)
    mid.update(c.n)
a = dict(c.n); ok, t = goto(4, 6, 90, half); pub.kill()
d1 = {n: mid.get(n, 0) - a.get(n, 0) for n in ('/teb_poses', '/trajectories')}; d2 = {n: c.n.get(n, 0) - mid.get(n, 0) for n in ('/teb_poses', '/trajectories')}
good = ok and d1['/trajectories'] > 10 and d2['/teb_poses'] > 10 and d2['/trajectories'] < 5; bad += not good
print('走到一半由 mppi 换成 teb：到了=%s %.0f s，换之前和刚换 %s，换了以后 %s，%s' % (ok, t, d1, d2, '对' if good else '不对'), flush=True)
print('运行中切换', '全部正确' if not bad else '%d 次不对' % bad); os._exit(0)
