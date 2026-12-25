#!/bin/bash
# 在 GitHub 的机器上用软件渲染跑一遍 Gazebo，逐个场景检查。用法: run_all.sh [场景...]
source /opt/ros/jazzy/setup.bash; source install/setup.bash
export OUT=$PWD/out CI=$PWD/src/elevator-robot-ros2/ci LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1 XDG_RUNTIME_DIR=/tmp/xdg RCUTILS_COLORIZED_OUTPUT=0
mkdir -p $OUT /tmp/xdg; chmod 700 /tmp/xdg
export DISPLAY=:99; Xvfb :99 -screen 0 1500x950x24 +extension GLX > /dev/null 2>&1 & sleep 2
MAP=$(ros2 pkg prefix --share xju_slam)/map; PTH=$(ros2 pkg prefix --share xju_slam)/path
PIDS=/tmp/pids; : > $PIDS
up(){ local n=$1; shift; setsid "$@" > $OUT/$n.log 2>&1 & echo $! >> $PIDS; }
down(){ for p in $(cat $PIDS); do kill -INT -- -$p 2>/dev/null; done; sleep 10; for p in $(cat $PIDS); do kill -9 -- -$p 2>/dev/null; done; pkill -9 -f "gz sim" ; pkill -9 -f "[r]viz2"; : > $PIDS; sleep 3; }
shot(){ timeout 30 import -window root $OUT/$1.png || true; }
errs(){ for f in "$@"; do grep -E "ERROR|\[Err\]|\[FATAL\]|process has died|Traceback" $OUT/$f.log | cut -c1-260 | sed 's/\[[0-9.]*\]//' | sort | uniq -c | sort -rn | head -${N:-8} | sed "s/^/   $f: /"; done; }
sec(){ echo; echo "=================== $* ($(date +%T))"; }
py(){ local t=$1; shift; timeout $t python3 -u $CI/"$@" || echo "!! 退出码 $?"; }

s_sensors(){ sec simple_world 传感器; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; NAME=simple py 900 sensors.py $MAP/simple.yaml; ros2 topic echo /fusion_analysis --once 2>/dev/null | head -14; errs sim; down; }
s_gui(){ sec Gazebo 界面; up gui ros2 launch xju_simu simple_world_launch.py; up rviz rviz2 -d $(ros2 pkg prefix --share xju_simu)/rviz/xju.rviz --ros-args -p use_sim_time:=true; sleep 90; shot gazebo_gui; errs gui rviz; down; }
s_nav(){ sec 二维定位 + Nav2 + 任务; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; up nav ros2 launch xju_pnc nav2_task_launch.py; py 1500 nav.py 4,6,90 8,6,0 0,0,0; shot nav2_task; py 1500 run_path.py $PTH/path_20221111_220337; shot nav2_task_path; errs sim nav; grep -c "Managed nodes are active" $OUT/nav.log; down; }
s_ackermann(){ sec 阿克曼; up sim ros2 launch xju_simu ackermann_launch.py gui:=false teleop:=false; sleep 25; timeout 60 ros2 control list_controllers; py 600 sensors.py $MAP/simple.yaml /scan,/imu,/joint_states; py 600 arc.py; errs sim; down; up sim2 ros2 launch xju_simu ackermann_launch.py gui:=false teleop:=false; up nav ros2 launch xju_pnc nav2_ackermann_launch.py; py 1500 nav.py 4,6,90 0,0,180; shot nav2_ackermann; errs sim2 nav; down; }
s_tricycle(){ sec 三轮; up sim ros2 launch xju_simu tricycle_launch.py gui:=false teleop:=false; sleep 25; timeout 60 ros2 control list_controllers; py 600 sensors.py "" /vlp_points,/imu,/joint_states; py 600 arc.py; errs sim; down; up sim2 ros2 launch xju_simu tricycle_launch.py gui:=false teleop:=false; up nav ros2 launch xju_pnc nav2_tricycle_launch.py; py 1500 nav.py 4,6,90; shot nav2_tricycle; errs sim2 nav; down; }
s_worlds(){ for w in apartment:apartment bigscene:complex traffic_world:traffic vslam_world:; do l=${w%%:*}; m=${w##*:}; sec 场景 $l; up w_$l ros2 launch xju_simu ${l}_launch.py gui:=false; [ $m ] && F=$MAP/$m.yaml || F=""; O=0,0; [ "$m" = traffic ] && O=0.6,0; MAPOFF=$O NAME=$l py 700 sensors.py "$F" /scan,/camera_front/image,/camera_front/depth/image,/camera_front/camera_info,/camera_front/depth/points; errs w_$l; down; done; }
s_mapping(){ sec slam_toolbox 建图; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; up map ros2 launch xju_slam mapping_launch.py; py 900 mapping.py $MAP/simple.yaml /map 60; timeout 60 ros2 run nav2_map_server map_saver_cli -f $OUT/map_slam_toolbox --ros-args -p use_sim_time:=true 2>&1 | tail -2; shot mapping; errs map; down; }
s_carto(){ sec Cartographer 建图 + 摆正; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; up carto ros2 launch xju_slam carto_launch.py; py 900 mapping.py $MAP/simple.yaml /carto_map 60; timeout 60 ros2 run nav2_map_server map_saver_cli -f $OUT/map_carto --ros-args -p use_sim_time:=true 2>&1 | tail -2; shot carto; errs carto; down; }
s_explore(){ sec 自主探索; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; up explore ros2 launch xju_explore explore_launch.py; py 2400 explore.py 600; timeout 60 ros2 run nav2_map_server map_saver_cli -f $OUT/map_explore --ros-args -p use_sim_time:=true 2>&1 | tail -2; shot explore; errs explore; down; }
s_loc3d(){ sec 三维定位 + 八叉树; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; up nav ros2 launch xju_pnc nav2_task_launch.py localization:=3d; py 1500 nav.py 4,6,90 0,0,0; shot nav2_3d; up octo ros2 launch xju_slam octomap_trans_launch.py; sleep 30; timeout 60 ros2 run nav2_map_server map_saver_cli -f $OUT/map_octo -t /projected_map --ros-args -p use_sim_time:=true 2>&1 | tail -2; errs nav octo; down; }
s_rtabmap(){ sec RTAB-Map; up sim ros2 launch xju_simu vslam_world_launch.py gui:=false; up rtab ros2 launch xju_slam xju_rtabmap_launch.py; py 900 topics.py 40 /rtabmap/map:nav_msgs/msg/OccupancyGrid /rtabmap/cloud_map:sensor_msgs/msg/PointCloud2 /voxel_cloud:sensor_msgs/msg/PointCloud2; shot rtabmap; errs rtab; down; }
s_dock(){ sec 二维码停靠; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; up nav ros2 launch xju_pnc nav2_task_launch.py rviz:=false; up tag ros2 launch xju_perception xju_bundle_launch.py; py 1800 dock.py; errs nav tag; down; }
s_percep(){ sec 动态障碍物 + 感知; up sim ros2 launch xju_simu bigscene_launch.py gui:=false; sleep 20; up dyn ros2 launch xju_pnc dynamic_objects_launch.py range:=4.0; up per ros2 launch xju_perception perception_launch.py; py 900 percep.py; shot perception; errs dyn per; down; }
s_misc(){ sec 录像 + GPS 融合 + 沿墙走; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; up vid ros2 launch video_recorder video_recorder_launch.py video_duration:=20 save_dir:=$OUT/video; up gps ros2 launch xju_slam module_navsat_launch.py; up wall ros2 run xju_pnc wall_follow_node --ros-args -p use_sim_time:=true; py 900 wall.py 60; errs vid gps wall; down; ls -la $OUT/video; }
for s in "$@"; do "s_$s"; done
echo "全部结束 $(date +%T)"
