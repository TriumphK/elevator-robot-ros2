## xju_orb_mono_launch.py
用 ORB-SLAM3 做单目视觉 SLAM，代替原来的 `orb_slam2_ros`。

### 先安装
ORB-SLAM3 没有安装包，要从源码编译三样东西：Pangolin、ORB-SLAM3 本身、它的 ROS 2 封装 [ORB_SLAM3_ROS2](https://github.com/zang09/ORB_SLAM3_ROS2)。下面的步骤在 Ubuntu 24.04 + Jazzy 上实际编译、运行过，一共十几分钟。几处 `sed` 是为了适应新的编译器和 Jazzy，不能省。

```bash
sudo apt install cmake libglew-dev libepoxy-dev libgl-dev libegl-dev libboost-serialization-dev libssl-dev \
                 libopencv-dev libeigen3-dev ros-jazzy-vision-opencv ros-jazzy-message-filters

# 1. Pangolin，负责显示窗口。视频部分和新版 FFmpeg 不兼容，用不到，关掉
cd ~
git clone -b v0.8 https://github.com/stevenlovegrove/Pangolin.git
cmake -S Pangolin -B Pangolin/build -DCMAKE_BUILD_TYPE=Release -DBUILD_TOOLS=OFF -DBUILD_EXAMPLES=OFF \
      -DBUILD_PANGOLIN_FFMPEG=OFF -DCMAKE_CXX_FLAGS="-include cstdint"
cmake --build Pangolin/build -j4
sudo cmake --install Pangolin/build
sudo ldconfig

# 2. ORB-SLAM3，脚本会顺便解压词典。最后能看到 lib/libORB_SLAM3.so 就是编好了
cd ~
git clone https://github.com/zang09/ORB-SLAM3-STEREO-FIXED.git ORB_SLAM3
cd ORB_SLAM3
sed -i 's/make -j$/make -j4/; /Sophus/,/make/ s/Release/Release -DBUILD_TESTS=OFF/' build.sh
bash build.sh
sudo make -C Thirdparty/Sophus/build install
ls lib/libORB_SLAM3.so

# 3. ROS 2 封装
cd ~/ros2_ws/src
git clone -b humble https://github.com/zang09/ORB_SLAM3_ROS2.git orbslam3_ros2
cd orbslam3_ros2
sed -i '/PYTHONPATH/d' CMakeLists.txt
sed -i "s#~/Install/ORB_SLAM/ORB_SLAM3#$HOME/ORB_SLAM3#" CMakeModules/FindORB_SLAM3.cmake
sed -i 's#cv_bridge/cv_bridge.h>#cv_bridge/cv_bridge.hpp>#' src/*/*.hpp    # Jazzy 里头文件改名了
sed -i 's/shared_ptr<rclcpp::Node>(this)/this/' src/*/*.cpp                 # 不改的话 RGB-D 一启动就退出
cd ~/ros2_ws && colcon build --packages-select orbslam3
source install/setup.bash
```

运行前让程序能找到这几个库，写进 `~/.bashrc` 就不用每次输入：

```bash
export LD_LIBRARY_PATH=$HOME/ORB_SLAM3/lib:$HOME/ORB_SLAM3/Thirdparty/DBoW2/lib:$HOME/ORB_SLAM3/Thirdparty/g2o/lib:$LD_LIBRARY_PATH
```

### 运行

```bash
# 终端 1
ros2 launch xju_simu vslam_world_launch.py
# 终端 2，词典在 ORB-SLAM3 源码的 Vocabulary 目录下
ros2 launch xju_slam xju_orb_mono_launch.py vocabulary:=$HOME/ORB_SLAM3/Vocabulary/ORBvoc.txt
# 终端 3
ros2 run xju_simu teleop_key
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `vocabulary` | 无，必须给 | `ORBvoc.txt` 的完整路径 |
| `settings` | `config/orb_mono.yaml` | 相机参数和特征点参数 |
| `image_topic` | `/camera_front/image` | 图像话题 |

### 话题

| 话题 | 类型 | 方向 |
| --- | --- | --- |
| `/camera_front/image` | `sensor_msgs/Image` | 订阅 |

结果显示在 ORB-SLAM3 自己的窗口里，这个封装不发布位姿话题和 TF。按 Ctrl-C 结束后，关键帧的轨迹存在当前目录的 `KeyFrameTrajectory.txt` 里（TUM 格式：时间、位置、四元数），等几秒让它写完。

### 正常现象
加载词典要十几秒，然后弹出两个窗口：一个是图像和特征点，一个是地图点和相机轨迹。单目要平移一段距离才能初始化，原地转圈不行；尺度也是不确定的。

### 换成自己的相机
复制一份 `config/orb_mono.yaml`，改 `Camera.fx`、`fy`、`cx`、`cy`、畸变参数、图像尺寸和帧率，再用 `settings:=` 指定。仿真相机的焦距由视场角算出：640 / tan(1.2386 / 2) = 897.8。

### 对应原工程
`slam/launch/xju_orb_mono.launch`
