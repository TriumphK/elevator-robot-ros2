from common import *
from rosidl_runtime_py.utilities import get_message
c = start(); T = [a.split(':') for a in sys.argv[2:]]
for k, t in T: c.sub(get_message(t), k, LATCH if 'map' in k else qos_profile_sensor_data)
c.drive(0.3, 0.3, float(sys.argv[1]), 800); c.stop(); c.wait_sim(5)
for k, t in T:
    m = c.last.get(k); print('%-28s %d 条 frame=%s' % (k, c.n.get(k, 0), m.header.frame_id if m else '!! 没有数据'), (m.width, m.height) if hasattr(m, 'point_step') else (m.info.width, m.info.height) if m is not None and hasattr(m, 'info') else '')
try: print('map->base_link', [round(v, 3) for v in c.est()], '真值', [round(v, 3) for v in c.pose()[:3]])
except Exception as e: print('!!', e)
os._exit(0)
