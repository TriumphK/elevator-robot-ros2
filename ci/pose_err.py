# 开着车走一圈，比较定位/建图给出的位姿和真值。odom <话题>：看里程计话题；tf：看 map->base_link
from common import *
c = start(); mode = sys.argv[1]; S = []
if mode == 'odom': c.sub(Odometry, sys.argv[2])
def rec():
    while True:
        time.sleep(.1)
        try:
            p = c.pose()
            if mode == 'odom': q = c.last[sys.argv[2]].pose.pose; e = (q.position.x, q.position.y, yaw(q.orientation))
            else: e = c.est()
            S.append((c.clk, *p[:3], *e))
        except Exception: pass
threading.Thread(target=rec, daemon=True).start(); w0 = time.time()
while not S and time.time() - w0 < 120: time.sleep(1)
print('等到第一个位姿用了 %.0f s' % (time.time() - w0), S[:1])
def go(wx, wy, lim=60):
    t0 = c.clk
    while c.clk - t0 < lim:
        x, y, a, _ = c.pose(); d = math.hypot(wx - x, wy - y)
        if d < 0.3: return
        e = wrap(math.atan2(wy - y, wx - x) - a); m = Twist(); m.angular.z = max(-0.4, min(0.4, 1.2 * e)); m.linear.x = 0.0 if abs(e) > 0.4 else 0.4; c.vel.publish(m); time.sleep(0.03)
for p in ((-3, 0), (-4, -2), (3, -2), (4, 2.3), (4, 6), (4, 2.3), (0, 0)): go(*p); c.stop(); c.wait_sim(1.5); s = S[-1] if S else None; print('到 (%.1f,%.1f) 真值 (%.2f,%.2f,%.0f°) 估计 (%.2f,%.2f,%.0f°) 误差 %.3f m %.1f°' % (*p, s[1], s[2], math.degrees(s[3]), s[4], s[5], math.degrees(s[6]), math.hypot(s[1] - s[4], s[2] - s[5]), math.degrees(abs(wrap(s[3] - s[6])))) if s else '!! 没有位姿', flush=True)
os._exit(0)
