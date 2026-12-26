# 车在动的时候，激光的时间戳和 TF 对不对得上：把激光按 时间戳+τ 的位姿画到场景里，看哪个 τ 离墙最近
from common import *
from scanmap import world_dist
from rclpy.time import Time
from rclpy.duration import Duration
c = start(); S = []; c.create_subscription(LaserScan, '/scan', S.append, qos_profile_sensor_data); D = world_dist(os.environ.get('WORLD', 'simple')); c.wait_sim(3)
def err(s, tau):
    t = c.buf.lookup_transform('odom', s.header.frame_id, Time.from_msg(s.header.stamp) + Duration(seconds=tau)).transform
    R = np.array(s.ranges); a = yaw(t.rotation) + s.angle_min + np.arange(len(R)) * s.angle_increment; ok = np.isfinite(R) & (R > s.range_min) & (R < s.range_max)
    return np.minimum(D(t.translation.x + R[ok] * np.cos(a[ok]), t.translation.y + R[ok] * np.sin(a[ok])), .3).mean()
for v, w, T in ((0, 0, 3), (-0.6, 0, 6), (0.6, 0, 6), (0, 0.5, 6)):
    S.clear(); c.drive(v, w, T); c.wait_sim(.1); L = S[8:-6]; c.stop(); c.wait_sim(1.5); taus = np.arange(-.4, .41, .04); E = []
    for tau in taus:
        e = []
        for s in L:
            try: e.append(err(s, float(tau)))
            except Exception: pass
        E.append(np.mean(e) if e else 9)
    k = int(np.argmin(E)); print('v %.1f w %.1f: %d 帧 时间戳处离墙 %.3f m，最好的偏移 %.2f s 离墙 %.3f m' % (v, w, len(L), E[len(E) // 2], taus[k], E[k]), flush=True)
os._exit(0)
