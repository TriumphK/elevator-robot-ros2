# 激光、建好的地图和场景碰撞体在激光高度的切片比较
from slice import *
def world_dist(world, z=0.06, r=0.02):
    """场景墙面的栅格，返回查询函数：世界坐标 -> 离最近的墙面多远（最多查到 0.3 m）"""
    P = polys(world, z); X = np.array([q for _, p in P for q in p]); lo, hi = X.min(0) - 1, X.max(0) + 1
    g = np.zeros((int((hi[1] - lo[1]) / r) + 1, int((hi[0] - lo[0]) / r) + 1), np.uint8); im = Image.fromarray(g); d = ImageDraw.Draw(im)
    for _, p in P:
        q = [((x - lo[0]) / r, (y - lo[1]) / r) for x, y in p]; d.line(q + q[:1], fill=1)
    k = np.array(im) > 0; D = np.where(k, 0, 99).astype(np.uint8)
    for n in range(1, 16):
        j = k.copy(); j[1:] |= k[:-1]; j[:-1] |= k[1:]; j[:, 1:] |= k[:, :-1]; j[:, :-1] |= k[:, 1:]; D[j & ~k] = n; k = j
    def f(x, y):
        i, j = ((x - lo[0]) / r).astype(int), ((y - lo[1]) / r).astype(int); ok = (i >= 0) & (j >= 0) & (i < k.shape[1]) & (j < k.shape[0]); o = np.full(len(x), 9.0); o[ok] = D[j[ok], i[ok]] * r; return o
    return f
