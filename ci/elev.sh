#!/bin/bash
# 电梯场景。用法: elev.sh 场景...
source /opt/ros/jazzy/setup.bash; source install/setup.bash
export OUT=$PWD/out CI=$PWD/src/elevator-robot-ros2/ci LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1 XDG_RUNTIME_DIR=/tmp/xdg RCUTILS_COLORIZED_OUTPUT=0
mkdir -p $OUT /tmp/xdg; chmod 700 /tmp/xdg
export DISPLAY=:99; Xvfb :99 -screen 0 1500x950x24 +extension GLX > /dev/null 2>&1 & sleep 2
PIDS=/tmp/pids; : > $PIDS
up(){ local n=$1; shift; setsid "$@" > $OUT/$n.log 2>&1 & echo $! >> $PIDS; }
tree(){ local c; for c in $(ps -o pid= --ppid $1); do tree $c; done; echo $1; }
down(){ local A="" p; for p in $(cat $PIDS); do A="$A $(tree $p)"; done; for p in $(cat $PIDS); do kill -INT -- -$p 2>/dev/null; done; sleep 10; for p in $A; do [ -d /proc/$p ] && kill -9 $p 2>/dev/null; done; : > $PIDS; sleep 3; }
shot(){ timeout 30 import -window root $OUT/$1.png || true; }
errs(){ for f in "$@"; do grep -aE "ERROR|\[Err\]|\[Wrn\]|\[FATAL\]|process has died|Traceback" $OUT/$f.log | cut -c1-260 | sed 's/\[[0-9.]*\]//' | sort | uniq -c | sort -rn | head -${N:-12} | sed "s/^/   $f: /"; done; }
sec(){ echo; echo "=================== $* ($(date +%T))"; }
py(){ local t=$1; shift; timeout $t python3 -u $CI/"$@" || echo "!! 退出码 $?"; }
s_ride(){ sec 轿厢里上下; up sim ros2 launch xju_simu elevator_world_launch.py gui:=false x_pos:=8.15 y_pos:=0.0 z_pos:=8.18 passengers:=${PASS:-false}; py 900 ride_check.py; errs sim; tail -5 $OUT/sim.log | cut -c1-200; down; }
s_gui(){ sec 界面; up sim ros2 launch xju_simu elevator_world_launch.py; up nav ros2 launch xju_elevator elevator_launch.py rviz:=false; (timeout 2400 ros2 run xju_elevator elevator_trial.py up > $OUT/trial.log 2>&1; touch /tmp/finished) & for i in $(seq 80); do sleep 8; shot gui_$i; [ -f /tmp/finished ] && break; done; cat $OUT/trial.log; errs sim nav; down; }
s_trip(){ sec 乘梯 $CASES; [ "$DDS" = cyclone ] && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; up sim ros2 launch xju_simu elevator_world_launch.py gui:=false $SIMARGS; up nav ros2 launch xju_elevator elevator_launch.py rviz:=${RVIZ:-false} $NAVARGS; T0=$(date +%s); rm -f /tmp/finished; [ "$RVIZ" = true ] && (for i in $(seq 60); do sleep 12; shot rviz_$i; [ -f /tmp/finished ] && break; done) & timeout ${TMO:-3000} ros2 run xju_elevator elevator_trial.py $CASES > $OUT/trial.log 2>&1; touch /tmp/finished; cat $OUT/trial.log; echo "用时 $(( $(date +%s)-T0 )) s"; echo "相机断流 $(grep -ac "Sensor camera fails, no data" $OUT/nav.log) 次, 旧数据 $(grep -ac "too old" $OUT/nav.log) 次"; grep -a "sensor_guard\|floor_manager\|ride_detector" $OUT/nav.log | sed 's/^\[\([a-z_0-9-]*\)\] \[\([A-Z]*\)\] \[\([0-9.]*\)\] \[[a-z_]*\]:/\2 \3/' | cut -c1-200 | tail -${NL:-120}; errs sim nav; down; }
# 高度、标签、激光都不能用，只能问人
s_ask(){ sed 's/^    initial_floor:.*/&\n    use_tag: false\n    use_laser: false/' install/xju_elevator/share/xju_elevator/config/elevator.yaml > /tmp/ask.yaml; grep -n "use_" /tmp/ask.yaml; CASES="imu_barometer_lost imu_barometer_lost_riding" NAVARGS="params_file:=/tmp/ask.yaml" s_trip; }
for s in "$@"; do "s_$s"; done
echo "全部结束 $(date +%T)"
cd $OUT; for f in *.png; do [ -f "$f" ] && convert "$f" -quality 60 "${f%.png}.jpg" && rm "$f"; done; for f in *.log; do tail -c 3000000 "$f" > t && mv t "$f"; done
cd ..; XZ_OPT=-6 tar cJf out.tar.xz out; ls -la out.tar.xz; echo BEGIN_OUT; base64 -w 200 out.tar.xz; echo END_OUT
