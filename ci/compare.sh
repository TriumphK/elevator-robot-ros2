#!/bin/bash
cd /tmp; B=https://github.com/k2-fsa/sherpa-onnx/releases/download
echo "=================== 有哪些中文模型"; curl -s "https://api.github.com/repos/k2-fsa/sherpa-onnx/releases/tags/tts-models" | python3 -c "
import json,sys
for a in json.load(sys.stdin).get('assets',[]):
    n=a['name'].lower()
    if any(k in n for k in ('zh','kokoro','melo','zipvoice','chinese')): print('  %-60s %6.0f MB'%(a['name'],a['size']/1e6))"
get(){ wget -q "$B/$1" -O m.tar.bz2 && tar xf m.tar.bz2 && rm m.tar.bz2 && echo "下载 $1" || echo "!! $1"; }
get asr-models/sherpa-onnx-sense-voice-zh-en-ja-ko-yue-int8-2024-07-17.tar.bz2; get asr-models/sherpa-onnx-paraformer-zh-small-2024-03-09.tar.bz2
case $PART in
  kokoro11) get tts-models/kokoro-multi-lang-v1_1.tar.bz2;;
  kokoro10) get tts-models/kokoro-multi-lang-v1_0.tar.bz2;;
  others) get tts-models/vits-melo-tts-zh_en.tar.bz2; get tts-models/vits-icefall-zh-aishell3.tar.bz2; get tts-models/matcha-icefall-zh-en.tar.bz2; wget -q $B/vocoder-models/vocos-16khz-univ.onnx; get tts-models/sherpa-onnx-vits-zh-ll.tar.bz2; for v in huayan-medium chaowen-medium xiao_ya-medium; do get tts-models/vits-piper-zh_CN-$v.tar.bz2; done;;
esac
for d in /tmp/kokoro* /tmp/vits* /tmp/matcha* /tmp/sherpa-onnx-vits*; do [ -d $d ] && { echo "--- $d"; ls $d | tr '\n' ' '; echo; head -c 700 $d/LICENSE 2>/dev/null; head -c 600 $d/README.md 2>/dev/null; echo; }; done
echo "=================== 比较"; python3 -u $GITHUB_WORKSPACE/ci/compare.py $GITHUB_WORKSPACE/ci/list.txt $PART 2>&1 | grep -v "resampler\|sample_rate\|^$"
