#!/bin/bash
# 电梯场景。用法: elev.sh 场景...
source /opt/ros/jazzy/setup.bash; source install/setup.bash
export OUT=$PWD/out CI=$PWD/src/elevator-robot-ros2/ci LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1 XDG_RUNTIME_DIR=/tmp/xdg RCUTILS_COLORIZED_OUTPUT=0
mkdir -p $OUT /tmp/xdg; chmod 700 /tmp/xdg
export DISPLAY=:99; Xvfb :99 -screen 0 1500x950x24 +extension GLX > /dev/null 2>&1 & sleep 2
PIDS=/tmp/pids; : > $PIDS
# SOUND=1：装一个假喇叭，把机器人真的放出来的声音录下来，最后用语音识别转成文字
if [ -n "$SOUND" ]; then
  apt-get install -y pulseaudio flac wget bzip2 python3-pip > /tmp/apt2.log 2>&1 || tail -5 /tmp/apt2.log; export HOME=/root
  pulseaudio -D --exit-idle-time=-1 --log-target=file:/tmp/pulse.log; sleep 2; pactl load-module module-null-sink sink_name=speaker; pactl set-default-sink speaker
  setsid parecord --device=speaker.monitor --latency-msec=20 --file-format=wav --rate=16000 --channels=1 $OUT/heard.wav > /tmp/rec.log 2>&1 & REC=$!; date +%s.%N > $OUT/heard_start.txt
fi
up(){ local n=$1; shift; setsid "$@" > $OUT/$n.log 2>&1 & echo $! >> $PIDS; }
tree(){ local c; for c in $(ps -o pid= --ppid $1); do tree $c; done; echo $1; }
down(){ local A="" p; for p in $(cat $PIDS); do A="$A $(tree $p)"; done; for p in $(cat $PIDS); do kill -INT -- -$p 2>/dev/null; done; sleep 10; for p in $A; do [ -d /proc/$p ] && kill -9 $p 2>/dev/null; done; : > $PIDS; sleep 3; }
shot(){ timeout 30 import -window root $OUT/$1.png || true; }
errs(){ for f in "$@"; do grep -aE "ERROR|\[Err\]|\[Wrn\]|\[FATAL\]|process has died|Traceback" $OUT/$f.log | cut -c1-260 | sed 's/\[[0-9.]*\]//' | sort | uniq -c | sort -rn | head -${N:-12} | sed "s/^/   $f: /"; done; }
sec(){ echo; echo "=================== $* ($(date +%T))"; }
py(){ local t=$1; shift; timeout $t python3 -u $CI/"$@" || echo "!! 退出码 $?"; }
s_gui(){ sec 界面; up sim ros2 launch xju_simu elevator_world_launch.py; up nav ros2 launch xju_elevator elevator_launch.py rviz:=false; (timeout 2400 ros2 run xju_elevator elevator_trial.py $CASES > $OUT/trial.log 2>&1; touch /tmp/finished) & for i in $(seq 200); do sleep 6; shot gui_$i; [ -f /tmp/finished ] && break; done; cat $OUT/trial.log; errs sim nav; down; }
# 近处看，相机跟着机器人上下
s_near(){ sec 近景 $CASES; [ -n "$MERGE" ] && python3 $CI/merge_scene.py install/xju_simu/share/xju_simu/config/elevator_passengers.yaml $MERGE; up sim ros2 launch xju_simu elevator_world_launch.py scene:=empty $SIMARGS; up nav ros2 launch xju_elevator elevator_launch.py rviz:=false; sleep 60; up cam python3 -u $CI/cam_follow.py $CAMPOSE; (timeout 2400 ros2 run xju_elevator elevator_trial.py $CASES > $OUT/trial.log 2>&1; touch /tmp/finished) & for i in $(seq 400); do sleep 2; shot near_$i; [ -f /tmp/finished ] && break; done; cat $OUT/trial.log; tail -5 $OUT/cam.log; errs sim nav; down; }
s_trip(){ sec 乘梯 $CASES; [ "$DDS" = cyclone ] && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; up sim ros2 launch xju_simu elevator_world_launch.py gui:=false scene:=empty $SIMARGS; up nav ros2 launch xju_elevator elevator_launch.py rviz:=${RVIZ:-false} $NAVARGS; T0=$(date +%s); rm -f /tmp/finished; [ "$RVIZ" = true ] && (for i in $(seq 60); do sleep 12; shot rviz_$i; [ -f /tmp/finished ] && break; done) & timeout ${TMO:-5400} ros2 run xju_elevator elevator_trial.py $CASES > $OUT/trial.log 2>&1; touch /tmp/finished; cat $OUT/trial.log; echo "用时 $(( $(date +%s)-T0 )) s"; echo "相机断流 $(grep -ac "Sensor camera fails, no data" $OUT/nav.log) 次, 旧数据 $(grep -ac "too old" $OUT/nav.log) 次"; grep -a "sensor_guard\|floor_manager\|ride_detector" $OUT/nav.log | sed 's/^\[\([a-z_0-9-]*\)\] \[\([A-Z]*\)\] \[\([0-9.]*\)\] \[[a-z_]*\]:/\2 \3/' | cut -c1-200 | tail -${NL:-120}; errs sim nav; down; }
# 机器人不能自己操作电梯，请人代按；高度、标签、激光也都不能用，只能问人是几楼
s_person(){ sed 's/^    initial_floor:.*/&\n    use_tag: false\n    use_laser: false\n    use_elevator: false/; s/^    controls:.*/    controls: ["person"]/' install/xju_elevator/share/xju_elevator/config/elevator.yaml > /tmp/person.yaml; grep -n "use_\|controls" /tmp/person.yaml; CASES="up leaving imu_barometer_lost" SIMARGS="attendant:=true" NAVARGS="params_file:=/tmp/person.yaml" s_trip; }
for s in "$@"; do "s_$s"; done
if [ -n "$SOUND" ]; then
  kill -INT $REC; sleep 2; ls -la $OUT/heard.wav; sec 喇叭里放了什么; pip install --break-system-packages sherpa-onnx 2>&1 | tail -1
  B=https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models; for m in sherpa-onnx-sense-voice-zh-en-ja-ko-yue-int8-2024-07-17 sherpa-onnx-paraformer-zh-small-2024-03-09; do (cd /tmp; wget -q $B/$m.tar.bz2 && tar xf $m.tar.bz2 && rm $m.tar.bz2); done
  ros2 run xju_elevator voice_node --list --ros-args --params-file $(ros2 pkg prefix --share xju_elevator)/config/elevator.yaml --params-file $(ros2 pkg prefix --share xju_elevator)/config/elevator_voice.yaml 2>/dev/null > /tmp/list.txt
  python3 $CI/voice_check.py heard; grep -a "Say:" $OUT/nav.log | sed 's/^.*\] \[\([0-9.]*\)\] \[[a-z_]*\]: /\1 /' | cut -c1-120; flac -s -8 -o $OUT/heard.flac $OUT/heard.wav && rm $OUT/heard.wav
fi
echo "全部结束 $(date +%T)"
cd $OUT; for f in *.png; do [ -f "$f" ] && convert "$f" -quality 60 "${f%.png}.jpg" && rm "$f"; done; for f in *.log; do tail -c 3000000 "$f" > t && mv t "$f"; done
cd ..; XZ_OPT=-6 tar cJf out.tar.xz out; ls -la out.tar.xz; echo BEGIN_OUT; base64 -w 200 out.tar.xz; echo END_OUT
