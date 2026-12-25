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

bld(){ colcon build "$@" --cmake-args -DCMAKE_BUILD_TYPE=Release > $OUT/build_$BN.log 2>&1; echo "编译退出码 $?"; grep -E "error:|Error |Finished|Failed|Summary|#warning|undefined reference" $OUT/build_$BN.log | sort | uniq -c | sort -rn | head -40 | cut -c1-300; source install/setup.bash; }
s_lio(){ sec LIO-SAM; BN=lio; apt-get install -y ros-jazzy-gtsam ros-jazzy-perception-pcl ros-jazzy-pcl-msgs > $OUT/apt_lio.log 2>&1; echo "apt 退出码 $?"; (cd src && git clone -q -b ros2 https://github.com/TixiaoShan/LIO-SAM.git && sed -i 's/find_package(Eigen REQUIRED)/find_package(Eigen3 REQUIRED)/; s/GTSAM Eigen)/GTSAM Eigen3)/' LIO-SAM/CMakeLists.txt); bld --packages-select lio_sam
 up sim ros2 launch xju_simu simple_world_launch.py gui:=false; up lio ros2 launch xju_slam lio_sam_mapping_launch.py; sleep 25; py 1200 pose_err.py odom /lio_sam/mapping/odometry; timeout 20 ros2 run tf2_ros tf2_echo map lio_lidar 2>&1 | sed -n '3,8p'; timeout 20 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | sed -n '3,8p'; shot lio; up octo ros2 launch xju_slam octomap_trans_launch.py cloud_topic:=/lio_sam/mapping/map_global; sleep 40; timeout 60 ros2 run nav2_map_server map_saver_cli -f $OUT/map_lio -t /projected_map --ros-args -p save_map_timeout:=10.0 2>&1 | tail -3; timeout 100 ros2 service call /lio_sam/save_map lio_sam/srv/SaveMap "{resolution: 0.1, destination: /Downloads/my_map/}" 2>&1 | tail -3; ls -la ~/Downloads/my_map; ros2 topic list > $OUT/topics_lio.txt; errs sim lio; down; ls -la ~/Downloads/LOAM; }
s_ndt(){ sec lidar_localization_ros2; BN=ndt; (cd src && git clone -q https://github.com/rsasaki0109/lidar_localization_ros2.git && git clone -q https://github.com/rsasaki0109/ndt_omp_ros2.git); rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy > $OUT/rosdep_ndt.log 2>&1; echo "rosdep 退出码 $?"; bld --packages-up-to lidar_localization_ros2
 up sim ros2 launch xju_simu simple_world_launch.py gui:=false; up ndt ros2 launch xju_slam lidar_localization_launch.py; sleep 25; py 1200 pose_err.py tf; shot ndt; errs sim ndt; down
 sec 行人跟踪; up sim2 ros2 launch xju_simu simple_world_launch.py gui:=false; up ppl ros2 launch xju_perception people_tracking_launch.py; sleep 25; py 900 pose_err.py tf; timeout 20 ros2 topic hz /bbox_marker 2>&1 | head -4; ros2 topic list > $OUT/topics_ppl.txt; shot people; errs sim2 ppl; down; }
s_orb(){ sec ORB-SLAM3; BN=orb; apt-get install -y cmake libglew-dev libepoxy-dev libgl-dev libegl-dev libboost-serialization-dev libssl-dev libopencv-dev libeigen3-dev ros-jazzy-vision-opencv ros-jazzy-message-filters > $OUT/apt_orb.log 2>&1; echo "apt 退出码 $?"
 W=$PWD; mkdir -p ~/orb; cd ~/orb; git -c advice.detachedHead=false clone -q --depth 1 -b v0.8 https://github.com/stevenlovegrove/Pangolin; (cmake -S Pangolin -B Pangolin/build -DCMAKE_BUILD_TYPE=Release -DBUILD_TOOLS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_PANGOLIN_FFMPEG=OFF -DCMAKE_CXX_FLAGS="-include cstdint" && cmake --build Pangolin/build -j4 && cmake --install Pangolin/build && ldconfig) > $OUT/pangolin.log 2>&1; echo "Pangolin 退出码 $?"; grep -E "error:|Error " $OUT/pangolin.log | head
 git clone -q --depth 1 https://github.com/zang09/ORB-SLAM3-STEREO-FIXED.git ORB_SLAM3; cd ORB_SLAM3; sed -i 's/make -j$/make -j4/; /Sophus/,/make/ s/Release/Release -DBUILD_TESTS=OFF/' build.sh; grep -n cmake build.sh; bash build.sh > $OUT/orbslam3.log 2>&1; echo "ORB-SLAM3 退出码 $?"; grep -E "error:|Error |undefined reference" $OUT/orbslam3.log | sort | uniq -c | sort -rn | head -20 | cut -c1-300; ls -la lib; (cd Thirdparty/Sophus/build && make install > /dev/null 2>&1); cd $W
 (cd src && git clone -q -b humble https://github.com/zang09/ORB_SLAM3_ROS2.git orbslam3_ros2 && cd orbslam3_ros2 && sed -i '/PYTHONPATH/d' CMakeLists.txt && sed -i 's#cv_bridge/cv_bridge.h>#cv_bridge/cv_bridge.hpp>#' src/*/*.hpp && sed -i 's/shared_ptr<rclcpp::Node>(this)/this/' src/*/*.cpp && sed -i "s#~/Install/ORB_SLAM/ORB_SLAM3#$HOME/orb/ORB_SLAM3#" CMakeModules/FindORB_SLAM3.cmake); bld --packages-select orbslam3
 V=$HOME/orb/ORB_SLAM3/Vocabulary/ORBvoc.txt; export LD_LIBRARY_PATH=$HOME/orb/ORB_SLAM3/lib:$HOME/orb/ORB_SLAM3/Thirdparty/DBoW2/lib:$HOME/orb/ORB_SLAM3/Thirdparty/g2o/lib:$LD_LIBRARY_PATH
 for k in rgbd mono raw; do sec ORB-SLAM3 $k; rm -f KeyFrameTrajectory.txt; up sim_$k ros2 launch xju_simu vslam_world_launch.py gui:=false
 if [ $k = raw ]; then sed 's/DepthMapFactor: 1000.0/DepthMapFactor: 1.0/' $(ros2 pkg prefix --share xju_slam)/config/orb_rgbd.yaml > /tmp/raw.yaml; up orb_$k ros2 run orbslam3 rgbd $V /tmp/raw.yaml --ros-args -r camera/rgb:=/camera_front/image -r camera/depth:=/camera_front/depth/image; else up orb_$k ros2 launch xju_slam xju_orb_${k}_launch.py vocabulary:=$V; fi
 sleep 60; py 900 wander.py 40 $OUT/truth_$k.txt; sleep 5; shot orb_$k; grep -v "one frame has been sent" $OUT/orb_$k.log | tail -14 | cut -c1-200; errs sim_$k orb_$k; for q in $(cat $PIDS); do kill -INT -- -$q 2>/dev/null; done; sleep 15; down; mv KeyFrameTrajectory.txt $OUT/traj_$k.txt; python3 $CI/evaltum.py $OUT/traj_$k.txt $OUT/truth_$k.txt $( [ $k = mono ] && echo mono || echo rgbd ); done; }
for s in "$@"; do "s_$s"; done
echo "全部结束 $(date +%T)"
# 产物打包成文本写进日志，方便取回来看
cd $OUT; for f in *.png; do [ -f "$f" ] && convert "$f" -quality 60 "${f%.png}.jpg" && rm "$f"; done; rm -rf video; for f in *.log; do tail -c 200000 "$f" > t && mv t "$f"; done
cd ..; tar cJf out.tar.xz out; ls -la out.tar.xz; echo BEGIN_OUT; base64 -w 200 out.tar.xz; echo END_OUT
