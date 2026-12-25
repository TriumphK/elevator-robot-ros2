from common import *
c = start(); c.sub(LaserScan, '/scan'); t0 = c.clk; A = []; w0 = time.time()
while c.clk - t0 < float(sys.argv[1]) and time.time() - w0 < 700: A.append(c.pose()[:2]); time.sleep(.1)
A = np.array(A); print('沿墙走 %.1f m 范围 x %.1f..%.1f y %.1f..%.1f' % (np.hypot(*np.diff(A, axis=0).T).sum(), A[:, 0].min(), A[:, 0].max(), A[:, 1].min(), A[:, 1].max())); os._exit(0)
