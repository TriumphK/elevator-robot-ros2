import os, sys
exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'task.py')).read())
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
c.sub(Image, '/camera_front/image'); c.sub(Range, '/ultra_left_front'); c.sub(Range, '/ultra_right_front')
nav = ActionClient(c, NavigateToPose, '/navigate_to_pose')
while not nav.wait_for_server(1.0): pass
c.wait_sim(5); g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'; g.pose.pose.position.x, g.pose.pose.position.y = 8.0, 7.9; g.pose.pose.orientation.z = g.pose.pose.orientation.w = math.sqrt(.5)
while True:
    f = nav.send_goal_async(g)
    w = time.time()
    while not f.done() and time.time() - w < 10: time.sleep(.02)
    if not f.done(): print("   没有答复，重发", flush=True); continue
    if f.result().accepted: break
    time.sleep(3)
r = f.result().get_result_async(); w0 = time.time()
while not r.done() and time.time() - w0 < 900: time.sleep(.2)
print('到码前', [round(v, 3) for v in c.pose()[:3]]); c.wait_sim(4); save_image(c.last['/camera_front/image'], 'dock_view.png')
for k in ('ar_marker_8', 'ar_marker_9', 'ar_marker_10'):
    try: t = c.buf.lookup_transform('map', k, rclpy.time.Time()).transform; q = t.rotation; print(k, 'map 下', round(t.translation.x, 3), round(t.translation.y, 3), round(t.translation.z, 3), 'z 轴', [round(v, 2) for v in (2 * (q.x * q.z + q.w * q.y), 2 * (q.y * q.z - q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y))])
    except Exception as e: print(k, '!!', str(e)[:100])
print('超声', round(c.last['/ultra_left_front'].range, 3), round(c.last['/ultra_right_front'].range, 3))
call(type=3); r = wait(['Back to QR success', 'timeout', 'failed'], 150); p = c.pose(); save_image(c.last['/camera_front/image'], 'dock_end.png')
print('停靠', r, '位置', [round(v, 3) for v in p[:3]], '超声', round(c.last['/ultra_left_front'].range, 3), round(c.last['/ultra_right_front'].range, 3)); os._exit(0)
