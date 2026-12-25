## xju_rtabmap_launch.py
用 RTAB-Map 做 RGB-D + 二维激光建图，也可以用建好的数据库做定位。

### 运行前

```bash
sudo apt install ros-jazzy-rtabmap-ros
```

### 建图

```bash
# 终端 1
ros2 launch xju_simu vslam_world_launch.py
# 终端 2
ros2 launch xju_slam xju_rtabmap_launch.py
# 终端 3
ros2 run xju_simu teleop_key
```

数据库自动保存在 `~/.ros/rtabmap.db`。**每次以建图方式启动都会清空上次的数据库**，要保留的先复制走。

### 定位
用上次建好的数据库：

```bash
ros2 launch xju_slam xju_rtabmap_launch.py localization:=true
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `rviz` | `true` | 是否打开 RViz |
| `rtabmap_viz` | `false` | 是否打开 RTAB-Map 自己的界面，可以看回环匹配 |
| `localization` | `false` | `true` 时只定位不建图 |

其余参数在 `config/rtabmap.yaml`，沿用原来的 launch。带斜杠的是 RTAB-Map 自己的参数，值都要写成字符串。

### 话题

| 话题 | 方向 | 说明 |
| --- | --- | --- |
| `/camera_front/image`、`/camera_front/depth/image`、`/camera_front/camera_info` | 订阅 | 深度相机 |
| `/scan`、`/odom` | 订阅 | |
| `/rtabmap/map` | 发布 | 激光生成的二维栅格地图 |
| `/rtabmap/cloud_map` | 发布 | 彩色点云地图 |
| `/voxel_cloud` | 发布 | 当前帧彩色点云，RViz 里看 |
| `map -> odom` | 发布 TF | |

### 常见问题
- **提示 `Did not receive data since 5 seconds`**：某个输入话题没有数据，或者时间差太大，用 `ros2 topic hz` 逐个看
- 和其他定位、建图的 launch 都会发 `map -> odom`，同一时间只能开一个

### 对应原工程
`slam/launch/xju_rtabmap.launch`
