# voice_check.py files|play|heard：语音识别转回文字，和原文比较
import glob, os, re, sys, time, wave
import numpy as np
OUT = os.environ['OUT']

def load(path):
    with wave.open(path) as f:
        a = np.frombuffer(f.readframes(f.getnframes()), '<i2').astype(np.float32) / 32768.0
        return a.reshape(-1, f.getnchannels())[:, 0], f.getframerate()

def models():
    import sherpa_onnx as s
    d = sorted(glob.glob('/tmp/sherpa-onnx-sense-voice*'))[0]; p = glob.glob('/tmp/sherpa-onnx-paraformer*')[0]
    m = lambda x: sorted(glob.glob(x + '/model.int8.onnx') + glob.glob(x + '/model*.onnx'))[0]
    return {'SenseVoice': s.OfflineRecognizer.from_sense_voice(model=m(d), tokens=d + '/tokens.txt', num_threads=4, use_itn=False, language='zh'),
            'Paraformer': s.OfflineRecognizer.from_paraformer(paraformer=m(p), tokens=p + '/tokens.txt', num_threads=4)}

def hear(r, a, rate):
    st = r.create_stream(); st.accept_waveform(rate, np.concatenate([np.zeros(rate // 4, np.float32), a, np.zeros(rate // 4, np.float32)])); r.decode_stream(st); return clean(st.result.text)

def clean(t): return re.sub(r'[^\u4e00-\u9fffA-Za-z0-9]', '', t)

def distance(a, b):
    d = list(range(len(b) + 1))
    for i, x in enumerate(a, 1):
        p, d[0] = d[0], i
        for j, y in enumerate(b, 1): p, d[j] = d[j], min(d[j] + 1, d[j - 1] + 1, p + (x != y))
    return d[-1]

LIST = [l.rstrip('\n').split('\t') for l in open('/tmp/list.txt')]
if sys.argv[1] == 'files':
    R = models()
    for kind in ('voice', 'espeak'):
        total = sum(len(clean(t)) for _, t in LIST); wrong = {k: 0 for k in R}; right = 0; seconds = 0.0
        print(f'--- {kind}')
        for name, text in LIST:
            a, rate = load(f'{OUT}/{kind}/{name}.wav'); seconds += len(a) / rate; got = {k: hear(r, a, rate) for k, r in R.items()}; want = clean(text)
            for k, g in got.items(): wrong[k] += distance(want, g)
            ok = want in got.values(); right += ok
            if not ok or (kind == 'espeak' and name in ('entering_F5', 'exiting_F5')): print(f'  {"" if ok else "✗ "}{name}: {want} | ' + ' | '.join(f'{k} {g}' for k, g in got.items()))
        print(f'{kind}: {len(LIST)} 句 {seconds:.0f} s，至少一个识别得一字不差 {right} 句；错字率 ' + '，'.join(f'{k} {100 * w / total:.1f}%' for k, w in wrong.items()), flush=True)
elif sys.argv[1] == 'play':
    import rclpy, threading
    from rclpy.node import Node
    from std_msgs.msg import String
    from xju_interfaces.msg import ElevatorPrompt as P
    rclpy.init(); n = Node('t'); T0 = time.time(); pub = n.create_publisher(P, 'elevator/prompt', 10)
    said = open('/tmp/said.txt', 'w')
    def cb(m):
        print('%6.2f   %s' % (time.time() - T0, m.data or '（停）'), flush=True); said.write('%.2f\t%s\n' % (time.time() - T0, m.data)); said.flush()
    n.create_subscription(String, 'voice/speaking', cb, 10); threading.Thread(target=lambda: rclpy.spin(n), daemon=True).start(); time.sleep(2)
    S = dict(LIST)
    # 一趟有人的行程：隔几秒说一句；最后两句故意挤在一起，后一句更要紧
    for t, name, gap in ((P.GO_FIRST, 'go_first', 1.6), (P.ENTERING, 'entering_F5', 8), (P.GOING, 'going_F5', 8), (P.ARRIVING, 'arriving_F5', 6), (P.EXITING, 'exiting_F5', 5),
                         (P.GO_FIRST, 'go_first', 4), (P.MAKE_WAY, 'make_way', 5), (P.THANKS, 'thanks', 4), (P.GOING, 'going_F1', 1.0), (P.HELP, 'help', 6)):
        m = P(); m.type = t; m.text = S[name]; pub.publish(m); print('%6.2f 要说 %s' % (time.time() - T0, m.text), flush=True); time.sleep(gap)
    os._exit(0)
else:
    # 按安静的地方切开，一段一段认
    R = models(); a, rate = load(f'{OUT}/heard.wav'); k = rate // 50; e = np.sqrt(np.mean(a[:len(a) // k * k].reshape(-1, k) ** 2, axis=1)); on = e > 0.005
    parts = []; i = 0
    while i < len(on):
        if on[i]:
            j = i; quiet = 0
            while j < len(on) and quiet < 20: quiet = 0 if on[j] else quiet + 1; j += 1
            parts.append((i * k, j * k)); i = j
        else: i += 1
    print(f'录到 {len(a) / rate:.0f} s，{len(parts)} 段')
    for b, c in parts: print(f'{b / rate:6.2f} s 起 {(c - b) / rate:.1f} s: ' + ' | '.join(f'{n} {hear(r, a[b:c], rate)}' for n, r in R.items()), flush=True)
