from common import *
c = start(); T = float(sys.argv[1])
for v, w, k in ((0.2, 0, .2), (0, .25, .2), (.2, .15, .3), (-.2, 0, .1), (0, -.25, .2)): c.drive(v, w, T * k, 400); c.stop(); c.wait_sim(1)
print('车', [round(v, 2) for v in c.pose()[:3]]); os._exit(0)
