# /xju_task：执行一条录好的路径
from common import *
from xju_interfaces.srv import XjuTask
c = start(); S = []
q = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
c.create_subscription(String, '/xju_task_status', lambda m: (S.append(m.data), print('   [%.0f] %s' % (c.clk, m.data), flush=True)), q)
cli = c.create_client(XjuTask, '/xju_task'); cli.wait_for_service(60)
def call(**k):
    r = XjuTask.Request()
    for a, b in k.items(): setattr(r, a, b)
    f = cli.call_async(r); t = time.time()
    while not f.done() and time.time() - t < 60: time.sleep(0.05)
    print('  ', k, '->', f.result().success, f.result().message, flush=True)
def wait(keys, lim):
    n, t = len(S), c.clk
    while c.clk - t < lim:
        for s in S[n:]:
            if any(k in s for k in keys): return s
        time.sleep(0.1)
