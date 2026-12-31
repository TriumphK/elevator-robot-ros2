#!/bin/bash
# run.sh <back|front> <趟数> <种子> [详细] ；NAV="参数=值;..." 改参数
. /home/claude/work/ros2build/env.sh; export ROS_LOG_DIR=/tmp/roslog ROS_DOMAIN_ID=${D:-81}; W=/home/claude/work/back_ros; Y=/tmp/mp_$$.yaml
cp /home/claude/work/back/xju_elevator/config/elevator_nav.yaml $Y; [ -n "$NAV" ] && python3 $W/nav_set.py $Y "$NAV" > /dev/null
$W/mp/mppi_sim "$@" --ros-args --params-file /home/claude/work/back/xju_pnc/config/nav2.yaml --params-file $Y 2>&1; rm -f $Y
