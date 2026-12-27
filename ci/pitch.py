# 每个声音的音高，用来核对哪些是女声、哪些是男声
import os, sys, numpy as np, sherpa_onnx as s
D = sys.argv[1]
k = s.OfflineTtsKokoroModelConfig(model=D + '/model.onnx', voices=D + '/voices.bin', tokens=D + '/tokens.txt', lexicon=D + '/lexicon-zh.txt', data_dir=D + '/espeak-ng-data', dict_dir=D + '/dict')
t = s.OfflineTts(s.OfflineTtsConfig(model=s.OfflineTtsModelConfig(kokoro=k, num_threads=os.cpu_count())))
def pitch(a, r):
    n = r // 25; f = []
    for i in range(0, len(a) - 2 * n, n // 2):
        x = a[i:i + 2 * n]; x = x - x.mean(); e = np.dot(x, x)
        if e < 0.5: continue
        c = np.correlate(x, x, 'full')[len(x) - 1:]; lo, hi = r // 400, r // 70; j = lo + int(np.argmax(c[lo:hi]))
        if c[j] > 0.5 * c[0]: f.append(r / j)
    return np.median(f) if f else 0
out = []
for i in range(t.num_speakers):
    a = t.generate('您先请，我去五楼。', sid=i, speed=1.0); out.append((i, pitch(np.array(a.samples), a.sample_rate)))
print(' '.join('%d:%.0f' % x for x in out))
