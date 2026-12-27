#!/bin/bash
# 生成录音，用语音识别转回文字核对；再真的放一遍，把喇叭里的声音录下来核对
source /opt/ros/jazzy/setup.bash; source install/setup.bash
export OUT=$PWD/out CI=$PWD/src/elevator-robot-ros2/ci; mkdir -p $OUT/espeak $OUT/voice
sec(){ echo; echo "=================== $* ($(date +%T))"; }
sec 工具; espeak-ng --version; which paplay aplay espeak-ng
pip install --break-system-packages sherpa-onnx 2>&1 | tail -1
B=https://github.com/k2-fsa/sherpa-onnx/releases/download; cd /tmp
get(){ for u in "$@"; do wget -q "$B/$u" -O m.tar.bz2 && tar xf m.tar.bz2 && rm m.tar.bz2 && { echo "下载 $u"; return 0; }; done; echo "!! 下载不了 $*"; }
get tts-models/vits-melo-tts-zh_en.tar.bz2
get asr-models/sherpa-onnx-sense-voice-zh-en-ja-ko-yue-int8-2024-07-17.tar.bz2 asr-models/sherpa-onnx-sense-voice-zh-en-ja-ko-yue-2024-07-17.tar.bz2
get asr-models/sherpa-onnx-paraformer-zh-small-2024-03-09.tar.bz2
ls -la /tmp/vits-melo-tts-zh_en; cat /tmp/vits-melo-tts-zh_en/LICENSE; ls /tmp/sherpa-onnx-*
sec 词典里怎么念; for w in 还 还没 还没到 没到 了 动了 着 挡着 着您 不好意思 出不去 要 一下 让一让 一让 开门键 重 楼 二楼 五楼 几楼 告诉 告诉我 负一楼 注意 请注意 按 按住 挡 挡一下 恢复 联系; do grep -m1 "^$w " vits-melo-tts-zh_en/lexicon.txt || echo "$w  词典里没有"; done
sec 录音; time ros2 run xju_elevator make_voice.py --model /tmp/vits-melo-tts-zh_en --output $OUT/voice; du -sh $OUT/voice
sec espeak-ng; ros2 run xju_elevator voice_node --list --ros-args --params-file $(ros2 pkg prefix --share xju_elevator)/config/elevator.yaml --params-file $(ros2 pkg prefix --share xju_elevator)/config/elevator_voice.yaml 2>/dev/null > /tmp/list.txt; wc -l /tmp/list.txt
while IFS=$'\t' read -r n t; do espeak-ng -v cmn -s 160 -w $OUT/espeak/$n.wav "$t" 2>/dev/null; done < /tmp/list.txt
for t in "我去五楼，还没到，您先请。" "我挡着您了，我先出去，您先请。" "我走不动了，请联系工作人员。" "不好意思，我要出电梯，麻烦让一下。"; do echo "$t $(espeak-ng -v cmn -q --ipa "$t" 2>&1 | tr '\n' ' ')"; done
sec 核对; python3 $CI/voice_check.py files
sec aplay 认不认得; for f in $OUT/voice/*.wav; do aplay -D null -q $f || echo "!! $f"; done; echo 检查完
sec 真的放一遍
pulseaudio -D --exit-idle-time=-1 2>&1 | tail -1; sleep 2; pactl load-module module-null-sink sink_name=speaker; pactl set-default-sink speaker
parecord --device=speaker.monitor --file-format=wav --rate=16000 --channels=1 $OUT/heard.wav & REC=$!; sleep 1
ros2 run xju_elevator voice_node --ros-args --params-file $(ros2 pkg prefix --share xju_elevator)/config/elevator.yaml --params-file $(ros2 pkg prefix --share xju_elevator)/config/elevator_voice.yaml -p voice_dir:=$OUT/voice > $OUT/voice_node.log 2>&1 & sleep 3
python3 $CI/voice_check.py play; kill -INT $REC; sleep 1; tail -5 $OUT/voice_node.log; pkill -INT -x voice_node; sleep 1
python3 $CI/voice_check.py heard
sec 结束
mkdir -p $OUT/flac; for f in $OUT/voice/*.wav $OUT/heard.wav; do flac -s -8 -o $OUT/flac/$(basename $f .wav).flac $f; done; cp $OUT/voice/index.txt $OUT/flac/; for n in entering_F5 go_first; do flac -s -8 -o $OUT/flac/espeak_$n.flac $OUT/espeak/$n.wav; done
rm -rf $OUT/voice $OUT/espeak $OUT/heard.wav; echo BEGIN_OUT; tar cJf - -C $(dirname $OUT) out | base64 -w 200; echo END_OUT
