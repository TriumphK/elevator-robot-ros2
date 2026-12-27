import glob, re, sys, time, os
import numpy as np, sherpa_onnx as s
LIST = [l.rstrip('\n').split('\t') for l in open(sys.argv[1])]; PART = sys.argv[2]; N = os.cpu_count()
HARD = ['entering_F2', 'entering_F5', 'going_F5', 'going_F1', 'arriving_F2', 'arriving_F4', 'exiting_F5', 'press_call', 'press_floor_F2', 'press_floor_F5', 'go_first', 'wait_next', 'step_out', 'recovered', 'call_F4', 'tell_floor']
m = lambda x: sorted(glob.glob(x + '/model.int8.onnx') + glob.glob(x + '/model*.onnx'))[0]
d = glob.glob('/tmp/sherpa-onnx-sense-voice*')[0]; p = glob.glob('/tmp/sherpa-onnx-paraformer*')[0]
R = {'S': s.OfflineRecognizer.from_sense_voice(model=m(d), tokens=d + '/tokens.txt', num_threads=N, use_itn=False, language='zh'), 'P': s.OfflineRecognizer.from_paraformer(paraformer=m(p), tokens=p + '/tokens.txt', num_threads=N)}
clean = lambda t: re.sub(r'[^\u4e00-\u9fffA-Za-z0-9]', '', t)
def hear(r, a, rate):
    st = r.create_stream(); z = np.zeros(rate // 3, np.float32); st.accept_waveform(rate, np.concatenate([z, a, z])); r.decode_stream(st); return clean(st.result.text)
def distance(a, b):
    d = list(range(len(b) + 1))
    for i, x in enumerate(a, 1):
        p, d[0] = d[0], i
        for j, y in enumerate(b, 1): p, d[j] = d[j], min(d[j] + 1, d[j - 1] + 1, p + (x != y))
    return d[-1]
def make(vits=None, matcha=None, kokoro=None, fst=''):
    c = s.OfflineTtsModelConfig(**({'vits': vits} if vits else {'matcha': matcha} if matcha else {'kokoro': kokoro}), num_threads=N)
    return s.OfflineTts(s.OfflineTtsConfig(model=c, rule_fsts=fst))
def test(tts, tag, sid, speed, names, show=False):
    bad = {k: 0 for k in R}; total = right = 0; secs = 0; t0 = time.time(); wrong = []
    for name, text in LIST:
        if names and name not in names: continue
        a = tts.generate(text, sid=sid, speed=speed); x = np.array(a.samples, np.float32); want = clean(text); total += len(want); secs += len(x) / a.sample_rate
        got = {k: hear(r, x, a.sample_rate) for k, r in R.items()}
        for k, g in got.items(): bad[k] += distance(want, g)
        ok = want in got.values(); right += ok
        if not ok: wrong.append(f'{want} | {got["S"]} | {got["P"]}')
    e = 50 * sum(bad.values()) / total; n = len(names) if names else len(LIST)
    print(f'{tag:34s} 错字 {e:5.1f}%  全对 {right:2d}/{n}  {secs:.0f} s 声音 算了 {time.time() - t0:.0f} s  {a.sample_rate} Hz', flush=True)
    if show: print('\n'.join('      ' + w for w in wrong), flush=True)
    return e
def kokoro(folder, sids, prefix):
    D = '/tmp/' + folder; tts = make(kokoro=s.OfflineTtsKokoroModelConfig(model=D + '/model.onnx', voices=D + '/voices.bin', tokens=D + '/tokens.txt', data_dir=D + '/espeak-ng-data', dict_dir=D + '/dict' if os.path.isdir(D + '/dict') else '', lexicon=D + '/lexicon-zh.txt'))
    print('speakers', tts.num_speakers)
    res = sorted((test(tts, f'{prefix} 声音 {i}', i, 1.0, HARD), i) for i in sids if i < tts.num_speakers)
    for _, i in res[:4]:
        for v in (1.0, 0.9): test(tts, f'{prefix} 声音 {i} 速度 {v} 全部', i, v, None, True)
if PART == 'kokoro11': kokoro('kokoro-multi-lang-v1_1', list(range(3, 103, 3)), 'kokoro1.1')
elif PART == 'kokoro10': kokoro('kokoro-multi-lang-v1_0', list(range(45, 53)), 'kokoro1.0')
else:
    D = '/tmp/vits-melo-tts-zh_en'; t = make(vits=s.OfflineTtsVitsModelConfig(model=D + '/model.onnx', lexicon=D + '/lexicon.txt', tokens=D + '/tokens.txt'))
    for v in (1.0, 0.9, 0.8, 0.7): test(t, f'melo 速度 {v}', 0, v, None, v == 0.8)
    D = '/tmp/matcha-icefall-zh-en'
    if os.path.isdir(D):
        try:
            t = make(matcha=s.OfflineTtsMatchaModelConfig(acoustic_model=D + '/model-steps-3.onnx', vocoder='/tmp/vocos-16khz-univ.onnx', lexicon=D + '/lexicon.txt', tokens=D + '/tokens.txt', data_dir=D + '/espeak-ng-data'))
            for v in (1.0, 0.9): test(t, f'matcha-zh-en 速度 {v}', 0, v, None, v == 1.0)
        except Exception as e: print('matcha', e)
    D = '/tmp/vits-icefall-zh-aishell3'
    if os.path.isdir(D):
        try:
            t = make(vits=s.OfflineTtsVitsModelConfig(model=m(D), lexicon=D + '/lexicon.txt', tokens=D + '/tokens.txt'))
            r = sorted((test(t, f'aishell3 声音 {i}', i, 1.0, HARD), i) for i in range(0, 174, 8)); test(t, f'aishell3 声音 {r[0][1]} 全部', r[0][1], 1.0, None, True)
        except Exception as e: print('aishell3', e)
    for D in glob.glob('/tmp/vits-piper-zh_CN*'):
        try:
            t = make(vits=s.OfflineTtsVitsModelConfig(model=glob.glob(D + '/*.onnx')[0], tokens=D + '/tokens.txt', data_dir=D + '/espeak-ng-data' if os.path.isdir(D + '/espeak-ng-data') else '', lexicon=D + '/lexicon.txt' if os.path.exists(D + '/lexicon.txt') else ''))
            for v in (1.0, 0.85): test(t, f'{os.path.basename(D)[5:]} 速度 {v}', 0, v, None, v == 1.0)
        except Exception as e: print(D, e)
