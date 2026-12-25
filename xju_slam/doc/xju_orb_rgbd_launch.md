## xju_orb_rgbd_launch.py
用 ORB-SLAM3 做RGB-D 视觉 SLAM，代替原来的 `orb_slam2_ros`。

### 先安装
ORB-SLAM3 没有安装包，要先编译 ORB-SLAM3 本身，再编译它的 ROS 2 封装 [ORB_SLAM3_ROS2](https://github.com/zang09/ORB_SLAM3_ROS2)：

1. 按 [ORB-SLAM3-STEREO-FIXED](https://github.com/zang09/ORB-SLAM3-STEREO-FIXED) 的说明编译 ORB-SLAM3，需要 Pangolin
2. 编译封装，编译前按它的 README 改两处路径（Python 的 `site-packages` 和 ORB_SLAM3 的位置）

```bash
cd ~/ros2_ws/src
git clone https://github.com/zang09/ORB_SLAM3_ROS2.git orbslam3_ros2
cd .. && colcon build --packages-select orbslam3
source install/setup.bash
```

封装的作者只在 Humble 上测试过，在 Jazzy 上可能要改 OpenCV 版本相关的几行。

### 运行

```bash
# 终端 1
ros2 launch xju_simu vslam_world_launch.py
# 终端 2，词典在 ORB-SLAM3 源码的 Vocabulary 目录下，压缩包要先解压
ros2 launch xju_slam xju_orb_rgbd_launch.py vocabulary:=$HOME/ORB_SLAM3/Vocabulary/ORBvoc.txt
# 终端 3
ros2 run xju_simu teleop_key
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `vocabulary` | 无，必须给 | `ORBvoc.txt` 的完整路径 |
| `settings` | `config/orb_rgbd.yaml` | 相机参数和特征点参数 |

### 话题

| 话题 | 类型 | 方向 |
| --- | --- | --- |
| `/camera_front/image` | `sensor_msgs/Image` | 订阅，彩色图 |
| `/camera_front/depth/image` | `sensor_msgs/Image` | 订阅，深度图，单位 m |

结果显示在 ORB-SLAM3 自己的窗口里，这个封装不发布位姿话题和 TF。

### 正常现象
加载词典要十几秒，然后弹出两个窗口：一个是图像和特征点，一个是地图点和相机轨迹。有深度，第一帧就能初始化。

### 换成自己的相机
复制一份 `config/orb_rgbd.yaml`，改 `Camera.fx`、`fy`、`cx`、`cy`、畸变参数、图像尺寸和帧率，以及深度图的单位 `DepthMapFactor`（深度单位是 mm 的相机写 1000），再用 `settings:=` 指定。仿真相机的焦距由视场角算出：640 / tan(1.2386 / 2) = 897.8。

### 对应原工程
`slam/launch/xju_orb_rgbd.launch`
