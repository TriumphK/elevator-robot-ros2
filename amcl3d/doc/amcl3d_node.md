## amcl3d_node
三维粒子滤波定位节点。

### 运行

```bash
ros2 run amcl3d amcl3d_node --ros-args \
  --params-file $(ros2 pkg prefix --share xju_slam)/config/amcl3d.yaml \
  -p map_path:=$(ros2 pkg prefix --share xju_slam)/map/simple.bt \
  -p use_sim_time:=true \
  -r laser_sensor:=vlp_points -r odometry:=odom_transform
```

这么长的命令一般写成 launch，见 [amcl3d_launch.py](../../xju_slam/doc/amcl3d_launch.md)。

### 话题

| 话题 | 类型 | 方向 | 说明 |
| --- | --- | --- | --- |
| `laser_sensor` | `sensor_msgs/PointCloud2` | 订阅 | 点云，会按 TF 转到 `base_link` |
| `odometry` | `geometry_msgs/TransformStamped` | 订阅 | 里程计，仿真里由 `xju_bridge_node` 发布 |
| `radiorange_sensor` | `xju_interfaces/RangePose` | 订阅 | 测距锚点，没有就不用管 |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | 订阅 | 重新给位姿 |
| `~/map_point_cloud` | `sensor_msgs/PointCloud2` | 发布 | 地图点云，有新的订阅者时才发 |
| `~/grid_slice` | `nav_msgs/OccupancyGrid` | 发布 | 概率栅格在某个高度的切片 |
| `~/particle_cloud` | `geometry_msgs/PoseArray` | 发布 | 粒子 |
| `~/pointcloud_filtered` | `sensor_msgs/PointCloud2` | 发布 | 滤波后的当前帧 |
| `~/range` | `visualization_msgs/Marker` | 发布 | 到测距锚点的连线 |
| `~/base_transform` | `geometry_msgs/TransformStamped` | 发布 | 定位结果 |
| `map -> odom` | TF | 发布 | |

`~/` 表示节点名，默认是 `/amcl3d_node/`。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `map_path` | 空，必须给 | 八叉树地图，`.bt` 或 `.ot` |
| `base_frame_id`、`odom_frame_id`、`global_frame_id` | `base_link`、`odom`、`map` | 坐标系 |
| `publish_odom_tf` | `false` | 是否由它发布 `odom -> base_link`。底盘已经发布时保持 `false` |
| `transform_tolerance` | `0.1` | `map -> odom` 的时间往后推多少，s |
| `set_initial_pose` | `true` | 启动时是否用下面的位姿初始化 |
| `init_x`、`init_y`、`init_z`、`init_a` | `0.0` | 初始位姿。地图原点在激光高度时，`init_z` 要写成负的激光高度 |
| `init_x_dev`、`init_y_dev`、`init_z_dev` | `0.05` | 初始粒子散开的范围，m |
| `init_a_dev` | `0.1` | 初始粒子的角度范围，rad |
| `num_particles` | `600` | 粒子数 |
| `odom_x_mod`、`odom_y_mod`、`odom_z_mod` | `0.1` | 里程计噪声，和走过的距离成比例。地面车把 `odom_z_mod` 设成 0 |
| `odom_a_mod` | `0.3` | 角度噪声 |
| `d_th`、`a_th` | `0.1` | 走多远（m）、转多少（rad）才更新一次 |
| `update_rate` | `100.0` | 最高更新频率，Hz |
| `resample_interval` | `0` | 隔几次更新重采样一次，0 表示每次都做 |
| `voxel_size` | `0.1` | 点云降采样的格子大小，m |
| `sensor_dev` | `0.05` | 点云测距误差，m |
| `sensor_range` | `0.5` | 测距锚点的误差，m |
| `alpha` | `0.5` | 点云的权重，`1 - alpha` 是测距锚点的权重 |
| `take_off_height` | `0.5` | 原来给无人机用：没有飞到这个高度之前只用里程计。地面车设成负数 |
| `publish_point_cloud_rate`、`publish_grid_slice_rate` | `1.0` | 每秒检查几次地图点云、切片有没有新的订阅者，有才发一次，Hz。地图点云有按 best effort 订阅的节点时（例如 `octomap_server`）每次检查都发，因为数据大，一次不一定收得全 |
| `grid_slice_z` | `0.5` | 切片的高度，m |

`xju_slam/config/amcl3d.yaml` 里是调好的数值。

### 正常现象
启动时先由地图计算概率栅格，终端提示 `Computing 3D occupancy grid done!`，`simple.bt` 不到 1 s，`complex.bt` 2 到 3 s、占 400 MB 内存。初始化以后就开始发 `map -> odom`，小车动起来粒子才更新。

### 常见问题
- **提示 `Odometry transform not received`**：没有 `odometry` 输入。仿真里检查 `xju_bridge_node` 有没有启动
- **提示 `AMCL jump detected`**：粒子跑飞了，发一次 `/initialpose` 重新开始

### 对应原工程
`thirdparty/amcl3d`。改掉的问题：重采样时下标越界，粒子权重全为 0 时位置跳到地图原点，给初始位姿时没有考虑里程计已经走过的距离。

概率栅格改成用距离变换计算，数值和原来一样，`simple.bt` 从 37 s 缩短到 0.5 s，所以不再存 `.grid` 缓存文件。
