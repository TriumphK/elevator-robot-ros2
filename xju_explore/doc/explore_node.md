## explore_node
探索节点：从地图里找边界，选一个目标交给 Nav2，到了再找下一个。`explore_launch.py` 已经启动它。

### 运行前
- Cartographer 在发 `/carto_map`
- Nav2 已经启动，静态地图用 `/explore_map`

### 运行

```bash
ros2 run xju_explore explore_node --ros-args -p use_sim_time:=true -r cmd_vel:=cmd_vel_nav
```

### 话题和服务

| 名字 | 类型 | 方向 |
| --- | --- | --- |
| `/carto_map` | `nav_msgs/OccupancyGrid` | 订阅 |
| `/explore_map` | `nav_msgs/OccupancyGrid` | 发布，去掉小噪点后的地图，给 Nav2 用 |
| `/cmd_vel` | `geometry_msgs/Twist` | 发布，只在开头转圈时用 |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | 调用 |
| `/explore_node/pause`、`resume`、`cancel` | `std_srvs/srv/Trigger` | 提供 |

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `map_frame` | `carto_map` | 地图坐标系 |
| `base_frame` | `base_link` | 车体坐标系 |
| `turn_speed` | `0.3` | 开头转圈的角速度，rad/s |
| `frontier_reso` | `2.0` | 去过的边界点周围这么大范围内不再去，m |
| `min_length` | `1.2` | 短于它的边界不去，m |
| `nearest_first` | `true` | `true` 先去最近的，`false` 先去最远的（原工程的实际效果） |

### 对应原工程
`explore/node/explore_node.cpp`、`explore/src/explore.cpp`、`explore/src/frontier_search.cpp`。原来挑的是最远的边界，直的边界也常常漏掉，改动后在自带地图上模拟，`simple` 能走完 100%，`apartment` 97.5%；原来的设置是 72% 和 52%。
