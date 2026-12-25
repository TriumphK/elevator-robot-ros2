# 关键帧轨迹和仿真真值对齐以后的误差。用法: evaltum.py 轨迹 真值 mono|rgbd
import sys, numpy as np
try: A = np.loadtxt(sys.argv[1], ndmin=2)
except Exception as e: print('!! 没有轨迹', e); sys.exit()
G = np.loadtxt(sys.argv[2], ndmin=2); A = A[(A[:, 0] >= G[0, 0]) & (A[:, 0] <= G[-1, 0])]
print('关键帧', len(A), '时间 %.1f..%.1f' % (A[0, 0], A[-1, 0]) if len(A) else '')
if len(A) < 3: sys.exit()
t = A[:, 0]; x, y = np.interp(t, G[:, 0], G[:, 1]), np.interp(t, G[:, 0], G[:, 2]); a = np.interp(t, G[:, 0], np.unwrap(G[:, 3]))
P = np.stack([x + .305 * np.cos(a), y + .305 * np.sin(a), np.full(len(t), .495)], 1); Q = A[:, 1:4]
def umeyama(Q, P, scale):
    mq, mp = Q.mean(0), P.mean(0); S = (P - mp).T @ (Q - mq) / len(Q); U, D, V = np.linalg.svd(S); E = np.eye(3); E[2, 2] = np.sign(np.linalg.det(U @ V)); R = U @ E @ V
    s = np.trace(np.diag(D) @ E) / ((Q - mq) ** 2).sum(1).mean() if scale else 1.0; return s, R, mp - s * R @ mq
s0, _, _ = umeyama(Q, P, True); s, R, tr = umeyama(Q, P, sys.argv[3] == 'mono'); e = np.linalg.norm((s * (R @ Q.T)).T + tr - P, axis=1)
print('%s 轨迹长 %.2f m，对齐后误差 均方根 %.3f m 最大 %.3f m；尺度因子 %.3f' % (sys.argv[3], np.linalg.norm(np.diff(P, axis=0), axis=1).sum(), (e ** 2).mean() ** .5, e.max(), s0))
