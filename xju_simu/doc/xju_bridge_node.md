## xju_bridge_node
做三件事：
- 把速度指令和里程计反馈换算成左右轮转速，合成一条消息，方便画曲线看底盘跟得好不好
- 把 `/odom` 转成 `TransformStamped`，`amcl3d` 用它做里程计输入
- 把深度相机的点云抽稀。原来 1280×720 的点云一帧 29 MB，Nav2 的代价地图按 best effort 订阅，绝大部分会丢，用不起来

`gz_world_launch.py` 和各个场景的 launch 默认已经启动它。

### 运行

```bash
ros2 run xju_simu xju_bridge_node --ros-args -p use_sim_time:=true
```

### 话题

| 话题 | 类型 | 方向 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | 订阅 |
| `/odom` | `nav_msgs/Odometry` | 订阅 |
| `/fusion_analysis` | `xju_interfaces/FusionAnalysis` | 发布，5 Hz |
| `/odom_transform` | `geometry_msgs/TransformStamped` | 发布，和 `/odom` 同频 |
| `/camera_front/depth/points` | `sensor_msgs/PointCloud2` | 订阅，下面这个话题有人订阅时才去订阅 |
| `/camera_front/depth/points_sparse` | `sensor_msgs/PointCloud2` | 发布，抽稀后的点云，最多 1.4 万个点 |

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `wheel_separation` | `0.35` | 左右轮间距，m |
| `wheel_radius` | `0.07` | 轮子半径，m |
| `publish_period` | `0.2` | `/fusion_analysis` 的发布周期，s |
| `cloud_stride` | `8` | 点云每隔几行、几列取一个点 |

### 画曲线

```bash
sudo apt install ros-jazzy-plotjuggler-ros
ros2 run plotjuggler plotjuggler
```

在 PlotJuggler 里选 ROS 2 Topic Subscriber，勾选 `/fusion_analysis`，把 `lwheel_control` 和 `lwheel_feedback` 拖到同一张图上对比。

### 对应原工程
`simu/src/xju_bridge.cpp`。原来的轮子加速度固定按 0.2 s 计算，和里程计的实际频率对不上，现在按两帧里程计的时间差算。
