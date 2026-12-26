# 阿克曼 / 三轮：按 cmd_vel 走圆弧，检查转弯半径
from common import *
c = start(); c.sub(JointState, '/joint_states'); c.wait_sim(3)
for v, w in ((0.5, 0.0), (0.5, 0.5), (0.5, -0.8), (-0.3, 0.3)):
    c.drive(v, w, 2); a = c.pose(); t0 = c.clk; L = 0; p0 = a
    m = Twist(); m.linear.x, m.angular.z = v, w
    while c.clk - t0 < 3:
        c.vel.publish(m); time.sleep(0.02); p = c.pose(); L += math.hypot(p[0] - p0[0], p[1] - p0[1]); p0 = p
    b = c.pose(); T = c.clk - t0; print('指令 v=%.2f w=%.2f  实际 v=%.3f w=%.3f' % (v, w, L / T * (1 if v > 0 else -1), wrap(b[2] - a[2]) / T), flush=True); c.stop(); c.wait_sim(1.5)
if '/joint_states' in c.last: print('joints', list(c.last['/joint_states'].name))
os._exit(0)
