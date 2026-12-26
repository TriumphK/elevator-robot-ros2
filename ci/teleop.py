from common import *
import subprocess, pty
rclpy.init(); c = C(); t = time.time()
while '/odom' not in c.last and time.time() - t < 90: time.sleep(.2)
if '/odom' not in c.last: print('没有里程计'); os._exit(1)
time.sleep(3)
def pose():
    o = c.last['/odom']; p = o.pose.pose; return p.position.x, p.position.y, yaw(p.orientation), o.twist.twist.linear.x, o.twist.twist.angular.z
def hold(name, s, begin=lambda: None, end=lambda: None):
    a = pose(); t0 = c.clk; w = time.time(); begin()
    while c.clk - t0 < s and time.time() - w < 60: time.sleep(.02)
    b = pose(); end(); print('%-14s %.1f s 走 %+.2f m 转 %+6.1f°  末速度 v %+.2f w %+.2f' % (name, c.clk - t0, (b[0]-a[0])*math.cos(a[2]) + (b[1]-a[1])*math.sin(a[2]), math.degrees(wrap(b[2]-a[2])), b[3], b[4]), flush=True)
x = lambda *a: subprocess.run(['xdotool', *a], capture_output=True, text=True)
if sys.argv[1] == 'window':
    t = time.time(); wid = ''
    while not wid and time.time() - t < 60: wid = x('search', '--name', '^ackermann_teleop$').stdout.split('\n')[0]; time.sleep(.5)
    print('窗口', wid or '没有出现'); x('windowfocus', '--sync', wid)
    dn = lambda *k: (lambda: [x('keydown', i) for i in k]); up = lambda *k: (lambda: [x('keyup', i) for i in k])
    hold('不按键', 1); hold('按住 W', 3, dn('w'), up('w')); hold('松开', 2); hold('按住 W A', 3, dn('w', 'a'), up('w', 'a')); hold('松开', 2)
    hold('按住 W D', 3, dn('w', 'd'), up('w', 'd')); hold('松开', 2); hold('按住 S', 3, dn('s'), up('s')); hold('松开', 2); x('key', 'q'); time.sleep(3)
    print('按 Q 以后窗口', x('search', '--name', '^ackermann_teleop$').stdout.split() or '已经关闭')
else:
    pid, fd = pty.fork()
    if pid == 0: os.execvp('ros2', ['ros2', 'run', 'xju_simu', 'teleop_key'])
    threading.Thread(target=lambda: [os.read(fd, 1000) for _ in iter(int, 1)], daemon=True).start(); time.sleep(5)
    k = lambda s: (lambda: os.write(fd, s.encode()))
    hold('按 5 下 w', 4, k('wwwww')); hold('按 3 下 a', 3, k('aaa')); hold('按 s', 2, k('s')); hold('按 3 下 x', 3, k('xxx')); hold('按 s', 2, k('s')); hold('按 4 下 w', 2, k('wwww'))
    os.write(fd, b'\x03'); hold('Ctrl-C', 2)
os._exit(0)
