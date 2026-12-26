from common import *
from rcl_interfaces.msg import Log
c = start(); L = []; c.create_subscription(Log, '/rosout', lambda m: L.append((c.clk, m.name, m.msg)), 200); c.sub(OccupancyGrid, '/map', LATCH); c.sub(OccupancyGrid, '/carto_map', LATCH)
t0, w0, k = c.clk, time.time(), 0
while c.clk - t0 < float(sys.argv[1]) and time.time() - w0 < 2200:
    time.sleep(1); E = [l for l in L if l[1] == 'explore_node']
    for l in E[k:]: print('  %.0f %s' % (l[0] or 0, l[2]), flush=True)
    k = len(E)
    if any('Explore finished' in l[2] for l in E): break
for n in ('/carto_map', '/map'):
    m = c.last.get(n)
    if m: G = np.array(m.data, dtype=np.int16); print(n, m.info.width, m.info.height, '空闲 %.0f m2' % (((G >= 0) & (G < 50)).sum() * m.info.resolution ** 2))
print('仿真 %.0f s 实际 %.0f s 位置' % (c.clk - t0, time.time() - w0), [round(v, 2) for v in c.pose()[:3]]); os._exit(0)
