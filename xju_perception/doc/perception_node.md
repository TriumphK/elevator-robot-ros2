## perception_node
处理 16 线激光点云：去掉自己的车身 → 分出地面 → 聚类 → 画外框 → 跨帧跟踪并估计速度。

### 运行

```bash
ros2 run xju_perception perception_node --ros-args -p use_sim_time:=true \
  --params-file $(ros2 pkg prefix --share xju_perception)/config/perception.yaml
```

### 话题

| 话题 | 类型 | 方向 | 说明 |
| --- | --- | --- | --- |
| `/vlp_points` | `sensor_msgs/PointCloud2` | 订阅 | 要有 `x` `y` `z` |
| `/ground_cloud` | `sensor_msgs/PointCloud2` | 发布 | 地面点 |
| `/non_ground_cloud` | `sensor_msgs/PointCloud2` | 发布 | 非地面点 |
| `/db_scan` | `sensor_msgs/PointCloud2` | 发布 | 聚类结果，每一类一个颜色 |
| `/cuboid_box` | `visualization_msgs/MarkerArray` | 发布 | 长方体外框 |
| `/prism_box` | `visualization_msgs/MarkerArray` | 发布 | 贴合轮廓的棱柱外框 |
| `/vel_marker` | `visualization_msgs/MarkerArray` | 发布 | 运动方向（箭头固定 2 m 长）、编号和速度 |

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `tracking_frame` | `odom` | 在哪个坐标系下跟踪。用 `odom` 或 `map` 时，得到的是目标自己的速度，不受小车移动影响 |
| `max_range` | `6.0` | 只看这么远以内的点，m |
| `car_size` | `0.2` | 激光周围这么大范围内是自己的车身，m |
| `eps` | `0.5` | 聚类距离，近于它的点连成一片，m |
| `min_pts` | `5` | 一类至少要有几个点 |
| `min_size` | `[0.0, 0.0, 0.0]` | 物体长宽高的下限，m |
| `max_size` | `[100.0, 100.0, 100.0]` | 物体长宽高的上限，m |
| `sensor_height` | `0.68` | 激光离地高度，m。**换车必改**，不对的话地面分不出来 |
| `clip_height` | `1.0` | 比激光高出这么多的点不要，m |

`config/perception.yaml` 里有每一项的取值，行人跟踪用 `config/people.yaml`。

### 常见问题
- **终端反复提示找不到坐标变换**：没有 `odom -> base_link` 的 TF。先把 `tracking_frame` 改成激光的坐标系 `top_laser_link` 试试
- **两个靠得近的物体被当成一个**：把 `eps` 调小
- **一个物体被分成几块**：把 `eps` 调大，远处激光线之间的间隔本来就大

### 对应原工程
`perception/src/main.cpp`、`perception/src/ukf.cpp`。原来跟踪是在激光坐标系下做的，小车一动，静止的墙也有速度；第一帧有好几个目标时只会记住一个。现在都改掉了。
