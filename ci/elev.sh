#!/bin/bash
# 在 GitHub 的机器上跑电梯场景。用法: elev.sh 场景
source /opt/ros/jazzy/setup.bash; source install/setup.bash
export OUT=$PWD/out CI=$PWD/src/elevator-robot-ros2/ci LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1 XDG_RUNTIME_DIR=/tmp/xdg RCUTILS_COLORIZED_OUTPUT=0
mkdir -p $OUT /tmp/xdg; chmod 700 /tmp/xdg
export DISPLAY=:99; Xvfb :99 -screen 0 1500x950x24 +extension GLX > /dev/null 2>&1 & sleep 2
PIDS=/tmp/pids; : > $PIDS
up(){ local n=$1; shift; setsid "$@" > $OUT/$n.log 2>&1 & echo $! >> $PIDS; }
tree(){ local c; for c in $(ps -o pid= --ppid $1); do tree $c; done; echo $1; }
down(){ local A="" p; for p in $(cat $PIDS); do A="$A $(tree $p)"; done; for p in $(cat $PIDS); do kill -INT -- -$p 2>/dev/null; done; sleep 10; for p in $A; do [ -d /proc/$p ] && kill -9 $p 2>/dev/null; done; : > $PIDS; sleep 3; }
shot(){ timeout 30 import -window root $OUT/$1.png || true; }
errs(){ for f in "$@"; do grep -E "ERROR|\[Err\]|\[FATAL\]|process has died|Traceback" $OUT/$f.log | cut -c1-260 | sed 's/\[[0-9.]*\]//' | sort | uniq -c | sort -rn | head -${N:-8} | sed "s/^/   $f: /"; done; }
sec(){ echo; echo "=================== $* ($(date +%T))"; }

s_unit(){ sec 单元测试; colcon test > $OUT/test.log 2>&1; colcon test-result --verbose | tail -60; for p in xju_elevator xju_gz_plugins; do grep -hE "\[  (PASSED|FAILED)" log/latest_test/$p/stdout.log | sort | uniq -c; done; }

s_gui(){ sec 界面; up sim ros2 launch xju_simu elevator_world_launch.py; up nav ros2 launch xju_elevator elevator_launch.py rviz:=false; (timeout 2400 ros2 run xju_elevator elevator_trial.py $CASES > $OUT/trial.log 2>&1; touch /tmp/finished) & for i in $(seq 200); do sleep 6; shot gui_$i; [ -f /tmp/finished ] && break; done; cat $OUT/trial.log; errs sim nav; down; }

s_trip(){ sec 乘梯 $CASES; [ "$DDS" = cyclone ] && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; up sim ros2 launch xju_simu elevator_world_launch.py gui:=false scene:=empty $SIMARGS; up nav ros2 launch xju_elevator elevator_launch.py rviz:=${RVIZ:-false} $NAVARGS; timeout 5400 ros2 run xju_elevator elevator_trial.py $CASES > $OUT/trial.log 2>&1; cat $OUT/trial.log; echo; grep -hE "\[ride_detector\]" $OUT/nav.log | sed 's/\[[0-9.]*\] //' | cut -c1-200 | tail -60; errs sim nav; down; }

# 请人代按；高度、标签、激光、电梯报告的都不许用来判断楼层，只能问人
s_person(){ sed 's/^    initial_floor:.*/&\n    use_tag: false\n    use_laser: false\n    use_elevator: false/; s/^    controls:.*/    controls: ["person"]/' install/xju_elevator/share/xju_elevator/config/elevator.yaml > /tmp/person.yaml; CASES="up leaving imu_barometer_lost" SIMARGS="attendant:=true" NAVARGS="params_file:=/tmp/person.yaml" s_trip; }

for s in "$@"; do "s_$s"; done
