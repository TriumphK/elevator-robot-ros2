#!/bin/bash
# 生成录音，用语音识别转回文字核对；再真的放一遍，把喇叭里的声音录下来核对
source /opt/ros/jazzy/setup.bash; source install/setup.bash
export OUT=$PWD/out CI=$PWD/src/elevator-robot-ros2/ci; mkdir -p $OUT/voice $OUT/voice_3
SHARE=$(ros2 pkg prefix --share xju_elevator); FILES="--params-file $SHARE/config/elevator.yaml --params-file $SHARE/config/elevator_voice.yaml"
sec(){ echo; echo "=================== $* ($(date +%T))"; }
sec 工具; which paplay aplay; pip install --break-system-packages sherpa-onnx 2>&1 | tail -1
B=https://github.com/k2-fsa/sherpa-onnx/releases/download; cd /tmp
get(){ wget -q "$B/$1" -O m.tar.bz2 && tar xf m.tar.bz2 && rm m.tar.bz2 && echo "下载 $1" || echo "!! 下载不了 $1"; }
get tts-models/kokoro-multi-lang-v1_1.tar.bz2
get asr-models/sherpa-onnx-sense-voice-zh-en-ja-ko-yue-int8-2024-07-17.tar.bz2
get asr-models/sherpa-onnx-paraformer-zh-small-2024-03-09.tar.bz2
sec 录音; time ros2 run xju_elevator make_voice.py --model /tmp/kokoro-multi-lang-v1_1 --output $OUT/voice; du -sh $OUT/voice
sec 另一个声音; ros2 run xju_elevator make_voice.py --model /tmp/kokoro-multi-lang-v1_1 --output $OUT/voice_3 --speaker 3 | tail -1; du -sh $OUT/voice_3
ros2 run xju_elevator voice_node --list --ros-args $FILES 2>/dev/null > /tmp/list.txt; wc -l /tmp/list.txt
sec 每个声音的音高; python3 $CI/pitch.py /tmp/kokoro-multi-lang-v1_1 2>/dev/null
sec 挑说法; python3 $CI/candidates.py 2>/dev/null
sec 核对; python3 $CI/voice_check.py files voice voice_3
sec aplay 认不认得; for f in $OUT/voice/*.wav; do aplay -D null -q $f 2>&1 | grep -v "Home directory" || true; [ ${PIPESTATUS[0]} = 0 ] || echo "!! $f"; done; echo 检查完
sec 真的放一遍
export HOME=/root XDG_RUNTIME_DIR=/tmp/xdg; mkdir -p $XDG_RUNTIME_DIR; chmod 700 $XDG_RUNTIME_DIR
pulseaudio -D --exit-idle-time=-1 --log-target=file:/tmp/pulse.log; sleep 2; pactl load-module module-null-sink sink_name=speaker; pactl set-default-sink speaker; pactl info | grep -i "default sink"
parecord --device=speaker.monitor --latency-msec=20 --file-format=wav --rate=16000 --channels=1 $OUT/heard.wav & REC=$!; sleep 1
ros2 run xju_elevator voice_node --ros-args $FILES -p voice_dir:=$OUT/voice > $OUT/voice_node.log 2>&1 & sleep 3
python3 $CI/voice_check.py play; kill -INT $REC; sleep 1; cat $OUT/voice_node.log; pkill -INT -x voice_node; sleep 1
python3 $CI/voice_check.py heard; tail -3 /tmp/pulse.log
sec 结束
for d in voice voice_3; do mkdir -p $OUT/flac/$d; for f in $OUT/$d/*.wav; do flac -s -8 -o $OUT/flac/$d/$(basename $f .wav).flac $f; done; cp $OUT/$d/index.txt $OUT/flac/$d/; done; flac -s -8 -o $OUT/flac/heard.flac $OUT/heard.wav
(cd $OUT/voice; sha256sum *.wav) > $OUT/flac/voice/sha256.txt
rm -rf $OUT/voice $OUT/voice_3 $OUT/heard.wav; du -sh $OUT; echo BEGIN_OUT; tar cJf - -C $(dirname $OUT) out | base64 -w 200; echo END_OUT
