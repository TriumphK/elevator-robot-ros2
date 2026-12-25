from common import *
c = start(); T = float(sys.argv[1]); F = open(sys.argv[2], 'w')
def rec(m): p = m.pose.pose.position; F.write('%.4f %.5f %.5f %.6f\n' % (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, yaw(m.pose.pose.orientation)))
c.create_subscription(Odometry, '/odom', rec, QoSProfile(depth=100))
for v, w, k in ((0.2, 0, .25), (.2, .2, .3), (.2, -.2, .3), (0, .3, .1), (-.2, 0, .1), (.2, .1, .2)): c.drive(v, w, T * k, 400); c.stop(); c.wait_sim(1)
F.flush(); print('车', [round(v, 2) for v in c.pose()[:3]]); os._exit(0)
