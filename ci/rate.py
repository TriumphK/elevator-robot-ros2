# 每个话题单独订阅，看 best effort 和 reliable 各能收到多少。车一直原地转，图像每帧都不一样
from common import *
c = start(); K = {'I': Image, 'P': PointCloud2}
for a in sys.argv[1:]:
    t, k = a.split(':')
    for name, q in (('best_effort', qos_profile_sensor_data), ('reliable', QoSProfile(depth=1))):
        st = []; s = c.create_subscription(K[k], t, lambda m: st.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9), q)
        c.wait_sim(4, 200); st.clear(); t0, w0 = c.clk, time.time(); c.wait_sim(8, 200); dt = c.clk - t0
        print('%-34s %-12s %5.1f Hz（仿真时间） 实时率 %.2f' % (t, name, len(set(st)) / dt, dt / (time.time() - w0)), flush=True)
        c.destroy_subscription(s); c.wait_sim(2, 200)
os._exit(0)
