#!/bin/bash
# 在 GitHub 的机器上用软件渲染跑一遍 Gazebo，逐个场景检查。用法: run_all.sh [场景...]
source /opt/ros/jazzy/setup.bash; source install/setup.bash
export OUT=$PWD/out CI=$PWD/src/elevator-robot-ros2/ci LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1 XDG_RUNTIME_DIR=/tmp/xdg RCUTILS_COLORIZED_OUTPUT=0
mkdir -p $OUT /tmp/xdg; chmod 700 /tmp/xdg
export DISPLAY=:99; Xvfb :99 -screen 0 1500x950x24 +extension GLX > /dev/null 2>&1 & sleep 2
MAP=$(ros2 pkg prefix --share xju_slam)/map; PTH=$(ros2 pkg prefix --share xju_slam)/path
PIDS=/tmp/pids; : > $PIDS
up(){ local n=$1; shift; setsid "$@" > $OUT/$n.log 2>&1 & echo $! >> $PIDS; }
tree(){ local c; for c in $(ps -o pid= --ppid $1); do tree $c; done; echo $1; }
down(){ local A="" p; for p in $(cat $PIDS); do A="$A $(tree $p)"; done; for p in $(cat $PIDS); do kill -INT -- -$p 2>/dev/null; done; sleep 10; for p in $A; do [ -d /proc/$p ] && kill -9 $p 2>/dev/null; done; : > $PIDS; sleep 3; grep -hE "process has died" $OUT/*.log 2>/dev/null | grep -v "exit code -2[,)]\|exit code 130\|exit code -15\|exit code -9" | sed "s/\[[0-9.]*\]//" | cut -c1-200 | sort | uniq -c | sed "s/^/   退出时 /"; }
shot(){ timeout 30 import -window root $OUT/$1.png || true; }
errs(){ for f in "$@"; do grep -E "ERROR|\[Err\]|\[FATAL\]|process has died|Traceback" $OUT/$f.log | cut -c1-260 | sed 's/\[[0-9.]*\]//' | sort | uniq -c | sort -rn | head -${N:-8} | sed "s/^/   $f: /"; done; }
sec(){ echo; echo "=================== $* ($(date +%T))"; }
py(){ local t=$1; shift; timeout $t python3 -u $CI/"$@" || echo "!! 退出码 $?"; }

s_sensors(){ sec simple_world 传感器; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; NAME=simple py 900 sensors.py $MAP/simple.yaml; timeout 20 ros2 topic echo /fusion_analysis xju_interfaces/msg/FusionAnalysis --once 2>/dev/null | head -14; errs sim; down; }
s_lag(){ sec 激光和 TF 的时间; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; py 900 lag.py; up nav ros2 launch xju_pnc nav2_task_launch.py; sleep 30; py 900 lag.py; shot lag; errs sim; down; }
s_points(){ T=/scan,/camera_front/image,/camera_front/depth/image,/camera_front/camera_info,/camera_front/depth/points; for v in "best_effort 0 DEFAULT" "reliable 1 DEFAULT" "best_effort 0 LARGE_DATA" "reliable 1 LARGE_DATA"; do set -- $v; sec 深度点云 $1 $3; [ $3 = LARGE_DATA ] && export FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA || unset FASTDDS_BUILTIN_TRANSPORTS; up pts_$1_$3 ros2 launch xju_simu bigscene_launch.py gui:=false; RELIABLE=$2 NAME=pts FW=0.5 py 400 sensors.py "" $T | grep "Hz\|实时率\|全部话题"; down; done; unset FASTDDS_BUILTIN_TRANSPORTS; }
s_gui(){ sec Gazebo 界面; up gui ros2 launch xju_simu simple_world_launch.py; up rviz rviz2 -d $(ros2 pkg prefix --share xju_simu)/rviz/xju.rviz --ros-args -p use_sim_time:=true; sleep 90; shot gazebo_gui; errs gui rviz; down; }
s_nav(){ sec 二维定位 + Nav2 + 任务; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; up nav ros2 launch xju_pnc nav2_task_launch.py; ros2 topic list > $OUT/topics.txt; ros2 node list > $OUT/nodes.txt; py 1500 nav.py 4,6,90 8,6,0 0,0,0; shot nav2_task; py 1500 run_path.py $PTH/path_20221111_220337; shot nav2_task_path; errs sim nav; grep -c "Managed nodes are active" $OUT/nav.log; down; }
s_ackermann(){ sec 阿克曼; up sim ros2 launch xju_simu ackermann_launch.py gui:=false teleop:=false; sleep 25; timeout 60 ros2 control list_controllers; py 600 sensors.py $MAP/simple.yaml /scan,/imu,/joint_states; py 600 arc.py; errs sim; down; up sim2 ros2 launch xju_simu ackermann_launch.py gui:=false teleop:=false; up nav ros2 launch xju_pnc nav2_ackermann_launch.py; py 1500 nav.py 4,6,90 8,6,0 9.2,-2.5,-90 -5,-2.5,180 0,0,0; shot nav2_ackermann; errs sim2 nav; down; }
s_tricycle(){ sec 三轮; up sim ros2 launch xju_simu tricycle_launch.py gui:=false teleop:=false; sleep 25; timeout 60 ros2 control list_controllers; py 600 sensors.py "" /vlp_points,/imu,/joint_states; py 600 arc.py; errs sim; down; up sim2 ros2 launch xju_simu tricycle_launch.py gui:=false teleop:=false; up nav ros2 launch xju_pnc nav2_tricycle_launch.py; py 1500 nav.py 4,6,90 8,6,0 9.2,-2.5,-90 -5,-2.5,180 0,0,0; shot nav2_tricycle; errs sim2 nav; down; }
s_worlds(){ for w in simple:simple apartment:apartment bigscene:complex traffic:traffic indoor20x20:; do l=${w%%:*}; m=${w##*:}; f=${l}_world_launch.py; [ $l = apartment ] && f=apartment_launch.py; [ $l = bigscene ] && f=bigscene_launch.py; [ $l = indoor20x20 ] && f=vslam_world_launch.py; sec 场景 $l; up w_$l ros2 launch xju_simu $f gui:=false; [ $m ] && F=$MAP/$m.yaml || F=""; O=0,0; [ "$m" = traffic ] && O=0.6,0; WORLD=$l FW=1.5 MAPOFF=$O NAME=$l py 700 sensors.py "$F" /scan,/camera_front/image,/camera_front/depth/image,/camera_front/camera_info,/camera_front/depth/points; errs w_$l; down; done; }
s_apartment(){ sec 公寓里导航; up sim ros2 launch xju_simu apartment_launch.py gui:=false; up nav ros2 launch xju_pnc nav2_launch.py map:=apartment.yaml; MAPOFF=-0.15,-0.05,0.2 py 1500 nav.py -5.6,-5.6,90 -10,2.6,0 0,0,0; shot nav2_apartment; errs sim nav; down; }
s_bigscene(){ sec 大场景导航; up sim ros2 launch xju_simu bigscene_launch.py gui:=false; up nav ros2 launch xju_pnc nav2_task_launch.py map:=complex.yaml; MAPOFF=0.05,0.1,0 py 1500 nav.py 0.5,10,90 -12.5,18,180 0,0,0; shot nav2_bigscene; errs sim nav; down; }
s_big3d(){ sec 大场景三维定位; up sim ros2 launch xju_simu bigscene_launch.py gui:=false; up loc ros2 launch xju_slam localization_3d_launch.py map2d:=3dcomplex.yaml map3d:=complex.bt; up nav ros2 launch xju_pnc nav2_task_launch.py localization:=none rviz:=false; INIT=-0.25,0.1,6.1 MAPOFF=-0.25,0.1,6.1 py 1800 nav.py 0.5,10,90 0,0,0; shot loc3d_bigscene; errs loc nav; down; }
s_traffic(){ sec 沿车道行驶; up sim ros2 launch xju_simu traffic_world_launch.py gui:=false; up nav ros2 launch xju_pnc nav2_task_launch.py map:=traffic.yaml; MAPOFF=0.6,-0.05,0.5 INIT=0.6,-1,0 py 1500 traffic.py 8,-11,0 0.6,-1,0; shot nav2_traffic; errs sim nav; down; }
s_lattice(){ sec 状态栅格规划; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; up nav ros2 launch xju_pnc nav2_lattice_launch.py; py 1500 nav.py 4,6,90 8,6,0 0,0,0; shot nav2_lattice; errs sim nav; down; }
s_zone(){ sec 禁行区 + 覆盖; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; up nav ros2 launch xju_pnc nav2_task_launch.py; py 1800 zone.py; shot nav2_zone; errs sim nav; down; }
s_mapping(){ sec slam_toolbox 建图; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; up map ros2 launch xju_slam mapping_launch.py; py 900 mapping.py $MAP/simple.yaml /map 60 simple; timeout 60 ros2 run nav2_map_server map_saver_cli -f $OUT/map_slam_toolbox --ros-args -p save_map_timeout:=10.0 2>&1 | tail -12; shot mapping; errs map; down; }
s_rate(){ sec 相机话题的帧率; up sim ros2 launch xju_simu bigscene_launch.py gui:=false; py 900 rate.py /camera_front/image:I /camera_front/depth/image:I /camera_front/depth/points:P /camera_front/depth/points_sparse:P; sec 录像; up vid ros2 launch video_recorder video_recorder_launch.py video_duration:=20 save_dir:=$OUT/video; python3 - <<'P'
import sys,os; sys.path.insert(0,os.environ['CI'])
from common import *
c=start(); c.drive(0,0.5,15); c.stop(); os._exit(0)
P
down; for f in $OUT/video/*.mp4; do python3 - $f <<'P'
import cv2,sys
v=cv2.VideoCapture(sys.argv[1]); n=u=0; last=None
while True:
    ok,f=v.read()
    if not ok: break
    g=f[200:,:,:].astype('int16'); n+=1
    if last is None or abs(g-last).mean()>0.5: u+=1
    last=g
print(sys.argv[1].split('/')[-1],'共',n,'帧，和上一帧不同的',u)
P
done; }
s_diag(){ sec 反复启动 $L $EXTRA 补回空白=$PAD 额外负载=$STRESS; for q in $(seq ${STRESS:-0}); do (while :; do :; done) & echo $! >> /tmp/busy; done
 [ "$PAD" = 1 ] && python3 - $MAP <<'P'
import sys,re,numpy as np
for n in ('simple','complex'):
    f=sys.argv[1]+'/'+n; b=open(f+'.pgm','rb').read().split(b'\n',4); w,h=map(int,b[2].split()); c=np.frombuffer(b[4],np.uint8).reshape(h,w)
    y=open(f+'.yaml').read(); ox,oy=map(float,re.search(r'origin: \[([-0-9.]+), ([-0-9.]+)',y).groups()); X,Y=round((ox+50)/.05),round((oy+50)/.05); H=1984
    g=np.full((H,H),205,np.uint8); g[H-Y-h:H-Y,X:X+w]=c; open(f+'.pgm','wb').write(b'P5\n%d %d\n255\n'%(H,H)+g.tobytes()); open(f+'.yaml','w').write(re.sub(r'origin: .*','origin: [-50.0, -50.0, 0.0]',y)); print(n,(h,w),'->',g.shape)
P
 for i in $(seq ${NLOOP:-12}); do up sim ros2 launch xju_simu simple_world_launch.py gui:=false; for w in $(seq 40); do timeout 3 ros2 topic echo /odom nav_msgs/msg/Odometry --once > /dev/null 2>&1 && break; done; up nav ros2 launch xju_pnc $L $EXTRA; ok=0; for w in $(seq 40); do sleep 1; grep -q "lifecycle_manager_navigation.*Managed nodes are active" $OUT/nav.log && { ok=1; break; }; grep -q "Failed to bring up" $OUT/nav.log && break; done
 echo "第 $i 次 成功=$ok 用时 $w s $(date +%T)"
 [ $ok = 0 ] && { BAD=$((BAD+1)); grep -a "lifecycle_manager-[0-9]*\]" $OUT/nav.log | tail -3 | cut -c1-180; cp $OUT/nav.log $OUT/nav_bad_$i.log; }; grep -a "Failed to change\|Failed to bring" $OUT/nav.log | cut -c1-200
 if [ $ok = 0 -a "$GDB" = 1 ]; then echo "---- 最后的日志"; grep -a "lifecycle_manager-11\|planner_server-7" $OUT/nav.log | tail -4 | cut -c1-200; P=$(pgrep -f "lib/nav2_planner/planner_server" | head -1); M=$(pgrep -f "__node:=lifecycle_manager_navigation" | head -1); echo "planner $P manager $M"; top -b -n 1 | head -20 | tail -14
  timeout 8 ros2 service call /planner_server/get_state lifecycle_msgs/srv/GetState 2>&1 | tail -2
  for q in $P $M; do echo "==== gdb $q"; timeout 120 gdb -p $q -batch -ex "set pagination off" -ex "thread apply all bt 14" > $OUT/gdb_${i}_$q.txt 2>&1; grep -c "^Thread" $OUT/gdb_${i}_$q.txt; done
  echo "---- 主线程"; for q in $P $M; do awk '/^Thread 1 /{f=1} f' $OUT/gdb_${i}_$q.txt | head -34 | cut -c1-230; done; cp $OUT/nav.log $OUT/nav_bad_$i.log; ls -la /dev/shm | wc -l; fi
 down; done; echo "合计 ${NLOOP:-12} 次，启动失败 ${BAD:-0} 次"; for q in $(cat /tmp/busy); do kill $q; done; }
s_mapvar(){ C=$(ros2 pkg prefix --share xju_slam)/config/mapping.yaml; sed 's/check_min_dist_and_heading_precisely: true/check_min_dist_and_heading_precisely: false/' $C > /tmp/m_old.yaml; cp $C /tmp/m_new.yaml; sed 's/distance_variance_penalty: 0.5/distance_variance_penalty: 0.3/' $C > /tmp/m_pen.yaml; for v in old new pen; do sec slam_toolbox $v; up sim_$v ros2 launch xju_simu simple_world_launch.py gui:=false; up map_$v ros2 launch xju_slam mapping_launch.py params_file:=/tmp/m_$v.yaml rviz:=false; py 900 mapping.py $MAP/simple.yaml /map 60 simple; timeout 60 ros2 run nav2_map_server map_saver_cli -f $OUT/map_$v --ros-args -p save_map_timeout:=10.0 2>&1 | tail -1; ros2 param get /slam_toolbox check_min_dist_and_heading_precisely; errs map_$v; down; done; }
s_carto(){ sec Cartographer 建图 + 摆正; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; up carto ros2 launch xju_slam carto_launch.py; py 900 mapping.py $MAP/simple.yaml /carto_map 60 simple; timeout 60 ros2 run nav2_map_server map_saver_cli -f $OUT/map_carto --ros-args -p save_map_timeout:=10.0 2>&1 | tail -4; shot carto; errs carto; down; }
s_explore(){ sec 自主探索; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; up explore ros2 launch xju_explore explore_launch.py; py 2400 explore.py 600; timeout 60 ros2 run nav2_map_server map_saver_cli -f $OUT/map_explore --ros-args -p save_map_timeout:=10.0 2>&1 | tail -4; shot explore; errs explore; down; }
s_loc3d(){ sec 三维定位 + 八叉树; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; up nav ros2 launch xju_pnc nav2_task_launch.py localization:=3d; py 1500 nav.py 4,6,90 0,0,0; shot nav2_3d; up octo ros2 launch xju_slam octomap_trans_launch.py; sleep 30; timeout 60 ros2 run nav2_map_server map_saver_cli -f $OUT/map_octo -t /projected_map --ros-args -p save_map_timeout:=10.0 2>&1 | tail -4; errs nav octo; down; }
s_rtabmap(){ sec RTAB-Map; up sim ros2 launch xju_simu vslam_world_launch.py gui:=false; up rtab ros2 launch xju_slam xju_rtabmap_launch.py; py 900 topics.py 40 /rtabmap/map:nav_msgs/msg/OccupancyGrid /rtabmap/cloud_map:sensor_msgs/msg/PointCloud2 /voxel_cloud:sensor_msgs/msg/PointCloud2; shot rtabmap; errs rtab; down; }
s_dock(){ sec 二维码停靠; up sim ros2 launch xju_simu simple_world_launch.py gui:=false; up nav ros2 launch xju_pnc nav2_task_launch.py rviz:=false; up tag ros2 launch xju_perception xju_bundle_launch.py; py 1800 dock.py; errs nav tag; down; }
s_percep(){ sec 动态障碍物 + 感知; up sim ros2 launch xju_simu bigscene_launch.py gui:=false; sleep 20; up dyn ros2 launch xju_pnc dynamic_objects_launch.py range:=4.0; up per ros2 launch xju_perception perception_launch.py; py 900 percep.py; shot perception; errs dyn per; down; }
s_misc(){ sec 录像 + GPS 融合 + 沿墙走; up sim ros2 launch xju_simu simple_world_launch.py gui:=false y_pos:=-3.0; up vid ros2 launch video_recorder video_recorder_launch.py video_duration:=20 save_dir:=$OUT/video; up gps ros2 launch xju_slam module_navsat_launch.py; up wall ros2 run xju_pnc wall_follow_node --ros-args -p use_sim_time:=true; py 900 wall.py 60; errs vid gps wall; down; ls -la $OUT/video; }
# 每种局部规划、全局规划各走一趟，再试运行中切换
s_swap(){ local c; for c in teb mppi rpp graceful dwb; do sec 局部规划 $c; up sim_$c ros2 launch xju_simu simple_world_launch.py gui:=false; up nav_$c ros2 launch xju_pnc nav2_launch.py rviz:=false controller:=$c; py 900 nav.py 4,6,90 8,6,0 0,0,0; errs sim_$c nav_$c; down; done
 for c in navfn_astar smac_2d theta_star; do sec 全局规划 $c; up sim_$c ros2 launch xju_simu simple_world_launch.py gui:=false; up nav_$c ros2 launch xju_pnc nav2_launch.py rviz:=false planner:=$c; py 900 nav.py 4,6,90 0,0,0; errs sim_$c nav_$c; down; done
 sec 运行中切换; up sim_s ros2 launch xju_simu simple_world_launch.py gui:=false; up nav_s ros2 launch xju_pnc nav2_launch.py rviz:=false spare_controllers:="mppi rpp" spare_planners:="theta_star smac_2d"; py 1500 swap.py; errs sim_s nav_s; down; }
for s in "$@"; do "s_$s"; done
echo "全部结束 $(date +%T)"
