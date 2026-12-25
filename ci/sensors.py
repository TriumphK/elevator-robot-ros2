# 差速小车：每个话题有没有数据、坐标系对不对、数值合不合理
from common import *
c = start()
mapfile = sys.argv[1] if len(sys.argv) > 1 else ''
T = {'/scan': LaserScan, '/vlp_points': PointCloud2, '/imu': Imu, '/camera_front/image': Image, '/camera_front/depth/image': Image,
     '/camera_front/depth/points': PointCloud2, '/camera_front/camera_info': CameraInfo, '/joint_states': JointState,
     '/ultra_left_front': Range, '/ultra_left_back': Range, '/ultra_right_back': Range, '/ultra_right_front': Range}
if len(sys.argv) > 2:
    T = {k: v for k, v in T.items() if k in sys.argv[2].split(',')}
for k, t in T.items():
    c.sub(t, k, QoSProfile(depth=2) if k.endswith('depth/points') and os.environ.get('RELIABLE', '1') == '1' else qos_profile_sensor_data)
w0 = time.time()
while any(k not in c.last for k in T) and time.time() - w0 < 120: time.sleep(0.2)
print('全部话题都来数据用了 %.0f s' % (time.time() - w0), [k for k in T if k not in c.last] or '')
c.wait_sim(2, 240)
c.n.clear(); w0, s0 = time.time(), c.clk
c.wait_sim(5, 240)
dt = c.clk - s0
print('实时率 %.2f' % (dt / (time.time() - w0)))
for k in ['/odom'] + list(T):
    m = c.last.get(k)
    print('%-30s %5.1f Hz  frame=%s' % (k, c.n.get(k, 0) / dt, m.header.frame_id if m else '!! 没有数据'))
print('odom', [round(v, 3) for v in c.pose()], c.last['/odom'].child_frame_id)
if '/imu' in c.last:
    m = c.last['/imu']; print('imu acc', [round(getattr(m.linear_acceleration, k), 2) for k in 'xyz'], 'yaw %.3f' % yaw(m.orientation))
if '/scan' in c.last:
    m = c.last['/scan']; R = np.array(m.ranges); print('scan', len(R), round(m.angle_min, 3), round(m.angle_max, 3), 'range', m.range_min, m.range_max, '有效', int(np.isfinite(R).sum()), '最近 %.2f' % np.nanmin(np.where(np.isfinite(R), R, np.nan)))
    if mapfile: print('激光和地图的墙重合 %.3f (%d 点)' % wall_match(c, mapfile, tuple(float(v) for v in os.environ.get('MAPOFF', '0,0').split(','))))
if '/vlp_points' in c.last:
    p, off = cloud(c.last['/vlp_points']); print('vlp', len(p), '字段', list(off), 'z %.2f..%.2f' % (p[:, 2].min(), p[:, 2].max()), '地面高度中位 %.3f' % np.median(p[p[:, 2] < -0.5, 2]) if (p[:, 2] < -0.5).any() else '没有地面点')
if '/camera_front/image' in c.last:
    m = c.last['/camera_front/image']; print('image', m.width, m.height, m.encoding); save_image(m, os.environ.get('NAME', 'cam') + '_rgb.png')
    m = c.last['/camera_front/depth/image']; print('depth', m.width, m.height, m.encoding); save_image(m, os.environ.get('NAME', 'cam') + '_depth.png')
    m = c.last['/camera_front/camera_info']; print('K', [round(v, 1) for v in m.k], 'frame', m.header.frame_id)
    if '/camera_front/depth/points' in c.last: p, _ = cloud(c.last['/camera_front/depth/points']); print('相机点云', len(p), 'x %.2f..%.2f y %.2f..%.2f z %.2f..%.2f' % (p[:, 0].min(), p[:, 0].max(), p[:, 1].min(), p[:, 1].max(), p[:, 2].min(), p[:, 2].max()))
for k in T:
    if 'ultra' in k and k in c.last: print(k, round(c.last[k].range, 3), c.last[k].min_range, c.last[k].max_range)
if '/joint_states' in c.last: print('joints', list(c.last['/joint_states'].name))
for f in ('laser_link', 'top_laser_link', 'camera_front_link', 'left_wheel_link', 'ultra_left_front_link'):
    try:
        t = c.buf.lookup_transform('base_link', f, rclpy.time.Time()).transform.translation; print('TF', f, round(t.x, 3), round(t.y, 3), round(t.z, 3))
    except Exception as e: print('TF', f, '!!', str(e)[:80])
FW = float(os.environ.get('FW', 3)); a = c.pose(); c.drive(0.5, 0, FW); c.stop(); c.wait_sim(1); b = c.pose(); print('前进 0.5 m/s %.1f s: 走了 %.2f m 横偏 %.3f 转 %.2f°' % (FW, (b[0]-a[0])*math.cos(a[2])+(b[1]-a[1])*math.sin(a[2]), -(b[0]-a[0])*math.sin(a[2])+(b[1]-a[1])*math.cos(a[2]), math.degrees(wrap(b[2]-a[2]))))
a = c.pose(); c.drive(0, 0.5, 3); c.stop(); c.wait_sim(1); b = c.pose(); print('原地转 0.5 rad/s 3 s: 转了 %.2f rad 平移 %.3f m' % (wrap(b[2]-a[2]), math.hypot(b[0]-a[0], b[1]-a[1])))
def scan_err(tag):
    from scanmap import world_dist
    s = c.last['/scan']; x, y, a, _ = c.pose(); t = c.buf.lookup_transform('base_link', s.header.frame_id, rclpy.time.Time()).transform
    R = np.array(s.ranges); th = a + yaw(t.rotation) + s.angle_min + np.arange(len(R)) * s.angle_increment; ok = np.isfinite(R) & (R > s.range_min) & (R < s.range_max)
    lx, ly = x + t.translation.x * math.cos(a) - t.translation.y * math.sin(a), y + t.translation.x * math.sin(a) + t.translation.y * math.cos(a)
    e = world_dist(W)(lx + R[ok] * np.cos(th[ok]), ly + R[ok] * np.sin(th[ok])); print('%s激光点离场景墙面: 平均 %.3f m, 0.05 m 以内 %.3f' % (tag, np.minimum(e, .3).mean(), (e <= 0.05).mean()))
W = os.environ.get('WORLD', '')
if W and '/scan' in c.last: c.wait_sim(0.5); scan_err('动过以后')
if mapfile and '/scan' in c.last:
    c.wait_sim(0.5); print('动过以后激光和地图的墙重合 %.3f (%d 点)' % wall_match(c, mapfile, tuple(float(v) for v in os.environ.get('MAPOFF', '0,0').split(','))))
os._exit(0)
