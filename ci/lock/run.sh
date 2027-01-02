#!/bin/bash
# 在 GitHub 的机器上比较规划器。用法: run.sh <名字> <参数文件（逗号分开）>。三套题一起跑：平常 80 趟、人多 60 + 120 趟
source /opt/ros/jazzy/setup.bash; source install/setup.bash
L=$PWD/src/elevator-robot-ros2/ci/lock; export PEOPLE2=1 ROS_LOG_DIR=/tmp/roslog; mkdir -p out
P="--params-file $L/nav2_main.yaml --params-file $L/vehicle.yaml"; for f in ${2//,/ }; do P="$P --params-file $L/cand/$f.yaml"; done
D=20; for s in test crowd crowd_test; do D=$((D + 1)); ROS_DOMAIN_ID=$D timeout 7200 install/lockstep/lib/lockstep/lockstep $L/$s.json out/$s.json $L/floors.yaml 1 --ros-args $P --params-file $L/lock.yaml --log-level error > out/$s.log 2>&1 & done; wait
for s in test crowd crowd_test; do echo "LOCK $1 $s $(grep -h RESULT out/$s.log || tail -3 out/$s.log)"; done
for s in test crowd crowd_test; do echo "JSON $1 $s $(python3 -c "
import json,sys
print(json.dumps([[q['i'],int(q['ok']),round(q['t'],2),q['hits'],round(q['wall'],3),round(q['person'],3),round(q['err'],3),round(q['turn'],2),round(q['jerk'],2),q['fails'],round(q['ms'],2),round(q['msmax']),q['over'],q['n']] for q in json.load(open('out/$s.json'))],separators=(',',':')))")"; done
