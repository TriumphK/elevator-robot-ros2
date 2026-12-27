# 同一个意思的几种说法，哪一种听得最清楚
import glob, os, sys, numpy as np, sherpa_onnx as s
sys.argv = ['x', 'none']; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import importlib.util
src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'voice_check.py')).read().split("LIST = ")[0]; exec(src)
D = '/tmp/kokoro-multi-lang-v1_1'
k = s.OfflineTtsKokoroModelConfig(model=D + '/model.onnx', voices=D + '/voices.bin', tokens=D + '/tokens.txt', lexicon=D + '/lexicon-zh.txt', data_dir=D + '/espeak-ng-data', dict_dir=D + '/dict')
t = s.OfflineTts(s.OfflineTtsConfig(model=s.OfflineTtsModelConfig(kokoro=k, num_threads=os.cpu_count()))); R = models()
for text in ['我挡住您了，我先出去，您先请。', '我挡路了，我先出去，您先请。', '不好意思，我挡路了，我先出去，您先请。', '不好意思，挡住您了，我先出去，您先请。', '不好意思，挡到您了，我先出去，您先请。', '我站在门口了，我先出去，您先请。', '我先出去，给您让路，您先请。']:
    for sid in (75, 3):
        a = t.generate(text, sid=sid, speed=1.0); want = clean(text); got = {n: hear(r, np.array(a.samples, np.float32), a.sample_rate) for n, r in R.items()}
        print(f'  {"好" if want in got.values() else "✗ "} 声音 {sid} {want} | ' + ' | '.join(got.values()), flush=True)
