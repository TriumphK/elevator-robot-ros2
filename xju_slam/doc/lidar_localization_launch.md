## lidar_localization_launch.py
在点云地图里用 NDT 匹配做三维定位，用 `lidar_localization_ros2` 代替只有 ROS 1 版本的 `hdl_localization` 和 `hdl_global_localization`。

### 先安装
这个包没有 Jazzy 的安装包，要从源码编译：

```bash
cd ~/ros2_ws/src
git clone https://github.com/rsasaki0109/lidar_localization_ros2.git
git clone https://github.com/rsasaki0109/ndt_omp_ros2.git
cd .. && rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to lidar_localization_ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

编译要几分钟到十几分钟。按这个步骤在 Jazzy 上编译、运行过。

### 运行

```bash
# 终端 1
ros2 launch xju_simu simple_world_launch.py
# 终端 2
ros2 launch xju_slam lidar_localization_launch.py
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `map_pcd` | `3dsimple.pcd` | 点云地图，`xju_slam/map` 目录下的文件名，或者完整路径 |
| `points_topic` | `/vlp_points` | 三维激光的话题 |
| `rviz` | `true` | 是否打开 RViz |

其余参数在 `config/lidar_localization.yaml`，NDT 的数值沿用原来的 `hdl_localization.launch`。

### 话题
- 订阅点云、`/odom`、`/imu`、`/initialpose`
- 发布 `/pcl_pose`、`/path`、`/initial_map` 和 `map -> odom` 的 TF

### 正常现象
RViz 里当前帧点云落在地图上。默认从原点开始；起点不同时点 2D Pose Estimate 给一个大致位姿。

### 注意
- 和 `localization_launch.py`、`localization_3d_launch.py` 都会发 `map -> odom`，同一时间只能开一个
- 原来的 `hdl_global_localization` 能在没有初始位姿时全局搜索。`lidar_localization_ros2` 自己带的 `quickstart.py` 也有这个功能，这里没有接进来

### 对应原工程
`slam/launch/hdl_localization.launch`、`slam/launch/hdl_global_localization.launch`
