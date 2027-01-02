#!/bin/bash
# 在 GitHub 的机器上跑电梯场景。用法: elev.sh 场景
source /opt/ros/jazzy/setup.bash; source install/setup.bash
export OUT=$PWD/out CI=$PWD/src/elevator-robot-ros2/ci LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1 XDG_RUNTIME_DIR=/tmp/xdg RCUTILS_COLORIZED_OUTPUT=0
mkdir -p $OUT /tmp/xdg; chmod 700 /tmp/xdg
export DISPLAY=:99; Xvfb :99 -screen 0 1500x950x24 +extension GLX > /dev/null 2>&1 & sleep 2
PIDS=/tmp/pids; : > $PIDS
up(){ local n=$1; shift; setsid "$@" > $OUT/$n.log 2>&1 & echo $! >> $PIDS; }
tree(){ local c; for c in $(ps -o pid= --ppid $1); do tree $c; done; echo $1; }
down(){ local A="" p; for p in $(cat $PIDS); do A="$A $(tree $p)"; done; for p in $(cat $PIDS); do kill -INT -- -$p 2>/dev/null; done; sleep 10; for p in $A; do [ -d /proc/$p ] && kill -9 $p 2>/dev/null; done; : > $PIDS; sleep 3; grep -hE "process has died" $OUT/*.log 2>/dev/null | grep -v "exit code -2[,)]\|exit code 130\|exit code -15\|exit code -9" | sed "s/\[[0-9.]*\]//" | cut -c1-200 | sort | uniq -c | sed "s/^/   退出时 /"; }
shot(){ timeout 30 import -window root $OUT/$1.png || true; }
errs(){ for f in "$@"; do grep -E "ERROR|\[Err\]|\[FATAL\]|process has died|Traceback" $OUT/$f.log | cut -c1-260 | sed 's/\[[0-9.]*\]//' | sort | uniq -c | sort -rn | head -${N:-8} | sed "s/^/   $f: /"; done; }
sec(){ echo; echo "=================== $* ($(date +%T))"; }

s_unit(){ sec 单元测试; colcon test > $OUT/test.log 2>&1; colcon test-result --verbose | tail -60; for p in xju_scheduler xju_rl_scheduler xju_elevator xju_gz_plugins xju_pnc; do grep -hE "\[  (PASSED|FAILED)" log/latest_test/$p/stdout.log | sort | uniq -c; done; }

s_gui(){ sec 界面; up sim ros2 launch xju_simu elevator_world_launch.py; up nav ros2 launch xju_elevator elevator_launch.py rviz:=false; (timeout 2400 ros2 run xju_elevator elevator_trial.py $CASES > $OUT/trial.log 2>&1; touch /tmp/finished) & for i in $(seq 200); do sleep 6; shot gui_$i; [ -f /tmp/finished ] && break; done; cat $OUT/trial.log; errs sim nav; down; }

s_trip(){ sec 乘梯 $CASES; [ "$DDS" = cyclone ] && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; up sim ros2 launch xju_simu elevator_world_launch.py gui:=false scene:=empty $SIMARGS; up nav ros2 launch xju_elevator elevator_launch.py rviz:=${RVIZ:-false} $NAVARGS; timeout 5400 ros2 run xju_elevator elevator_trial.py $CASES > $OUT/trial.log 2>&1; cat $OUT/trial.log; echo; grep -hE "\[ride_detector\]" $OUT/nav.log | sed 's/\[[0-9.]*\] //' | cut -c1-200 | tail -60; errs sim nav; down; }

# 请人代按；高度、标签、激光、电梯报告的都不许用来判断楼层，只能问人
s_person(){ sed 's/^    initial_floor:.*/&\n    use_tag: false\n    use_laser: false\n    use_elevator: false/; s/^    controls:.*/    controls: ["person"]/' install/xju_elevator/share/xju_elevator/config/elevator.yaml > /tmp/person.yaml; CASES="up leaving imu_barometer_lost" SIMARGS="attendant:=true" NAVARGS="params_file:=/tmp/person.yaml" s_trip; }

s_sched(){ sec 调度 $PKG ${SCENE:-empty}; up sim ros2 launch xju_simu elevator_world_launch.py gui:=false scene:=${SCENE:-empty}; up nav ros2 launch xju_elevator elevator_launch.py rviz:=false; up sched ros2 launch $PKG $LAUNCH sim_battery:=true battery_faster:=20.0 clock_start:=10.0; timeout 7200 ros2 run xju_scheduler scheduler_trial.py > $OUT/trial.log 2>&1; echo "退出码 $?"; cat $OUT/trial.log; echo; grep -h "scheduler_node\|battery_sim_node" $OUT/sched.log | sed 's/\[[0-9]*\.[0-9]*\] //' | cut -c1-200 | tail -60; errs sim nav sched; down; }

s_fleet(){ local p; for p in "xju_scheduler fleet_sim_launch.py" "xju_rl_scheduler rl_fleet_sim_launch.py"; do sec 虚拟机队 $p; up fleet ros2 launch $p seed:=2; for i in $(seq 1500); do sleep 1; grep -q "The day is over" $OUT/fleet.log && break; done; grep -E "fleet_sim_node|Schedule" $OUT/fleet.log | sed 's/\[[0-9]*\.[0-9]*\] //' | cut -c1-200 | tail -12; errs fleet; down; done; }

# 六台机器人，一趟坐两台、坐一台各跑一天
s_fleet6(){ local n; for n in ${LIMITS:-2 1}; do sec 虚拟机队 $PKG 六台，一趟 $n 台; up fleet$n ros2 launch $PKG $LAUNCH params_file:=$(ros2 pkg prefix --share xju_scheduler)/config/fleet_sim_6robots.yaml tasks:=360.0 seed:=${SEED:-2} robot_limit:=$n; for i in $(seq 1500); do sleep 1; grep -q "The day is over" $OUT/fleet$n.log && break; done; grep -E "fleet_sim_node|Schedule" $OUT/fleet$n.log | sed 's/\[[0-9]*\.[0-9]*\] //' | cut -c1-200 | tail -12; errs fleet$n; down; done; }

# Nav2 的障碍层，两路 LaserScan 会不会崩溃
s_race(){ sec 两路 LaserScan; dpkg -l ros-jazzy-nav2-costmap-2d ros-jazzy-laser-geometry | tail -2; timeout 3000 python3 $CI/race_test.py; }

# 倒着进、正着进比一比：MODE=back 或者 front
s_back(){ sed "s/^    enter_backward:.*/    enter_backward: $([ "$MODE" = back ] && echo true || echo false)/" install/xju_elevator/share/xju_elevator/config/elevator.yaml > /tmp/back.yaml; grep -n enter_backward /tmp/back.yaml; python3 $CI/elev_set.py /tmp/back.yaml "$SET"; [ -n "$NAV" ] && python3 $CI/nav_set.py $(readlink -f install/xju_elevator/share/xju_elevator/config/elevator_nav.yaml) "$NAV"; sec $MODE 乘梯 $CASES; [ -n "$DWELL" ] && W=$(readlink -f install/xju_simu/share/xju_simu/worlds/elevator.sdf) && sed -i "s#<door_dwell>.*</door_dwell>#<door_dwell>$DWELL</door_dwell>#" $W && grep -n door_dwell $W; up sim ros2 launch xju_simu elevator_world_launch.py gui:=false scene:=empty $SIMARGS; up nav ros2 launch xju_elevator elevator_launch.py rviz:=false params_file:=/tmp/back.yaml $NAVARGS; up track python3 $CI/track.py; timeout 6000 ros2 run xju_elevator elevator_trial.py $CASES > $OUT/trial.log 2>&1; cat $OUT/trial.log; echo; grep -q "^=====" $OUT/trial.log || { echo "没有开始，导航最后的输出"; grep -v "Message Filter" $OUT/nav.log | tail -90 | cut -c1-230; }; grep TRACK $OUT/track.log | head -${TRACK:-4000}; grep -hE "back_camera|Cannot see|Someone is close|BackIn|Backward|No valid|Failed to make progress|collision|not feasible|missed its desired rate|patience" $OUT/nav.log | cut -c1-200 | sort | uniq -c | sort -rn | head -30; [ -n "$DIAG" ] && grep -E "controller_server|costmap|Message Filter" $OUT/nav.log | grep -vE "Received a goal|Passing new path|Reached the goal|Created|instantiated|Setting" | tail -120 | cut -c1-260; grep -hE "TRK |Sensor (lidar3d|laser|odom)|Scan source" $OUT/nav.log | cut -c1-420; errs sim nav track; down; }

for s in "$@"; do "s_$s"; done
