# 开着车按路点走一圈，再把建好的地图和录好的地图比较
from common import *
c = start(); c.sub(OccupancyGrid, sys.argv[2], LATCH); c.sub(OccupancyGrid, '/map', LATCH)
w0 = time.time()
while sys.argv[2] not in c.last and time.time() - w0 < 90: time.sleep(1)   # 和平时用法一样，建图节点起来以后再开车
print('等到第一张地图用了 %.0f s' % (time.time() - w0)); c.wait_sim(3)
def go(wx, wy, lim=60):
    t0 = c.clk
    while c.clk - t0 < lim:
        x, y, a, _ = c.pose(); d = math.hypot(wx - x, wy - y)
        if d < 0.3: return True
        e = wrap(math.atan2(wy - y, wx - x) - a); m = Twist(); m.angular.z = max(-0.5, min(0.5, 1.5 * e)); m.linear.x = 0.0 if abs(e) > 0.5 else 0.6; c.vel.publish(m); time.sleep(0.03)
    print('!! 到不了', wx, wy); return False
for p in ((0, 0.5), (-4.5, 0), (-4, -2.3), (4, -2), (4, 2.3), (4, 7.5), (4, 2.3), (9, 2.3), (8.5, 6), (9.2, 2.3), (9.2, -2), (9, 2.3), (0, 0)): go(*p)
c.stop(); c.wait_sim(8)
g, r, o = load_map(sys.argv[1])
for k in dict.fromkeys([sys.argv[2], '/map']):
    m = c.last.get(k)
    if m is None: print('!! 没有', k); continue
    G = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width); q = m.info.resolution
    print(k, G.shape, '分辨率 %.2f 空闲 %.0f m2 占据 %d 格' % (q, ((G >= 0) & (G < 50)).sum() * q * q, (G > 65).sum()), 'frame', m.header.frame_id, '原点 (%.2f, %.2f, %.3f)' % (m.info.origin.position.x, m.info.origin.position.y, yaw(m.info.origin.orientation)))
    j, i = np.where(G > 65); a = yaw(m.info.origin.orientation); X, Y = (i + .5) * q, (j + .5) * q
    wx, wy = m.info.origin.position.x + X * math.cos(a) - Y * math.sin(a), m.info.origin.position.y + X * math.sin(a) + Y * math.cos(a)
    occ = g < 100; K = occ.copy()
    for _ in range(3): K[1:] |= K[:-1]; K[:-1] |= K[1:]; K[:, 1:] |= K[:, :-1]; K[:, :-1] |= K[:, 1:]
    ii, jj = ((wx - o[0]) / r).astype(int), ((wy - o[1]) / r).astype(int); ok = (ii >= 0) & (jj >= 0) & (ii < g.shape[1]) & (jj < g.shape[0])
    print('   建出的墙有 %.3f 落在录好的地图的墙上（0.15 m 以内）' % K[jj[ok], ii[ok]].mean() if ok.any() else '   没有墙')
    if len(sys.argv) > 4:
        from scanmap import world_dist
        e = world_dist(sys.argv[4])(wx, wy); print('   建出的墙离场景墙面 平均 %.3f m，0.1 m 以内 %.3f' % (np.minimum(e, .3).mean(), (e <= 0.1).mean()))
os._exit(0)
