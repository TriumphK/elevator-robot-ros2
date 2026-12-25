from common import *
from visualization_msgs.msg import MarkerArray
c = start(); S = []
def cb(m):
    for k in m.markers:
        if k.type == 9: S.append((c.clk, k.pose.position.x, k.pose.position.y, float(k.text.split()[-1])))
c.create_subscription(MarkerArray, '/vel_marker', cb, 10); c.wait_sim(25, 700); A = np.array(S); print('目标 %d 个' % len(A))
for n, y, v in (('方块', 2, .5), ('圆柱', -3, .6), ('球', -5, .8)):
    B = A[(abs(A[:, 2] - y) < .8) & (abs(A[:, 1]) < 4)] if len(A) else A
    print(n, len(B), '速度中位 %.2f 应为 %.1f' % (np.median(B[:, 3]), v) if len(B) else '没有')
os._exit(0)
