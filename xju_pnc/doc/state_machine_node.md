## state_machine_node
任务状态机：录路径、走路径、沿车道行驶、二维码停靠，都通过服务 `/xju_task` 控制。`nav2_task_launch.py` 等已经启动它。

### 单独运行

```bash
ros2 run xju_pnc state_machine_node --ros-args -p use_sim_time:=true -p controller_id:=TrackPath
```

需要 Nav2 已经激活，否则执行任务时会回复 `Nav2 is not ready`。

### 服务 `/xju_task`
类型 `xju_interfaces/srv/XjuTask`，`type` 决定做哪类事，`command` 决定具体动作。

| type | command | 作用 |
| --- | --- | --- |
| 0 执行路径 | 0 | 开始，`path_name` 是路径文件名；暂停时再发一次就是继续 |
| | 1 | 暂停 |
| | 2 | 停止 |
| 1 录制 | 0 | 开始录制，`path_name` 留空时用当前时间命名 |
| | 1 | 结束，保存成示教路径 |
| | 2 | 结束，按录下的区域生成弓字形覆盖路径 |
| | 3 | 结束，按录下的区域生成回字形覆盖路径 |
| | 4 | 结束，丢弃 |
| | 5 | 结束，把点选的点两两连成车道，`map` 是地图名 |
| 2 加载车道 | | `map` 是地图名 |
| 3 二维码停靠 | | |

### 录一条路径再走一遍

```bash
ros2 service call /xju_task xju_interfaces/srv/XjuTask "{type: 1, command: 0, path_name: my_path}"
# 用键盘遥控或者 RViz 发目标，把想走的路线走一遍
ros2 service call /xju_task xju_interfaces/srv/XjuTask "{type: 1, command: 1}"
# 执行：先导航到路径起点，再沿着走
ros2 service call /xju_task xju_interfaces/srv/XjuTask "{type: 0, command: 0, path_name: my_path}"
```

### 覆盖一块区域

```bash
ros2 service call /xju_task xju_interfaces/srv/XjuTask "{type: 1, command: 0, path_name: my_zone}"
# RViz 里点 Publish Point，再点地图，依次点出区域的顶点（每点一个都要重新点一次工具）
ros2 service call /xju_task xju_interfaces/srv/XjuTask "{type: 1, command: 2}"
ros2 service call /xju_task xju_interfaces/srv/XjuTask "{type: 0, command: 0, path_name: my_zone}"
```

不点选也可以，开着车沿区域边界走一圈，录下的路径就当成边界。

### 沿车道行驶

```bash
ros2 launch xju_pnc nav2_task_launch.py map:=traffic.yaml
ros2 service call /xju_task xju_interfaces/srv/XjuTask "{type: 2, map: traffic}"
```

之后用 RViz 的 2D Goal Pose 发目标（发到 `/traffic_goal`），小车会先到最近的车道，沿车道的方向走，再离开车道去终点。加载一个不存在的地图名就会清空车道，恢复成普通导航。

画新车道：录制时用 Publish Point 依次点起点、终点、起点、终点……，每两个点是一条单行道，最后用 `{type: 1, command: 5, map: 地图名}` 保存。保存的文件一行一条车道：

```
起点x 起点y === 终点x 终点y 能接着走的车道编号...
```

编号从 0 开始，按行数。点选只能画出车道，哪条能接哪条要自己打开文件补在行尾。

### 二维码停靠

```bash
ros2 launch xju_perception xju_bundle_launch.py
# 让相机看到二维码之后
ros2 service call /xju_task xju_interfaces/srv/XjuTask "{type: 3}"
```

先导航到二维码正前方 1 m，再用左前、右前两个超声波把车头对正、慢慢靠到 0.1 m。

### 走路径时遇到障碍
前方 1.3 m 内的路径被挡住时停车等待，状态变成 `Run: Wait`。5 s 内障碍移走就接着走；一直不走就导航到障碍后面的路径上，绕过去继续。

路径离墙太近，控制器不肯往前走时，导航到路径前方 0.5 m 处再接着走；前面一直没有能走的点，就放弃这一段，去走下一段。

### 话题

| 话题 | 类型 | 方向 | 说明 |
| --- | --- | --- | --- |
| `/xju_task_status` | `std_msgs/String` | 发布 | 当前状态和任务结果 |
| `/record_path` | `nav_msgs/Path` | 发布 | 正在录的，或者正在执行的整条路径 |
| `/record_zone` | `geometry_msgs/PolygonStamped` | 发布 | 点选的区域 |
| `/current_pose` | `geometry_msgs/PoseStamped` | 发布 | 正在去的点 |
| `/traffic_route` | `visualization_msgs/MarkerArray` | 发布 | 车道 |
| `/traffic_route_points` | `nav_msgs/Path` | 发布 | 沿车道规划出的点 |
| `/goal_pose` | `geometry_msgs/PoseStamped` | 发布 | 没有车道时转发目标 |
| `/cmd_vel` | `geometry_msgs/Twist` | 发布 | 停车和二维码靠近时用，launch 里重映射到 `/cmd_vel_nav` |
| `/traffic_goal` | `geometry_msgs/PoseStamped` | 订阅 | 目标点 |
| `/clicked_point` | `geometry_msgs/PointStamped` | 订阅 | RViz 的 Publish Point |
| `/global_costmap/costmap`、`_updates` | | 订阅 | 判断路径有没有被挡住 |
| `/ultra_left_front`、`/ultra_right_front` | `sensor_msgs/Range` | 订阅 | 二维码靠近 |

`/xju_task_status` 的内容：`Idle`、`Record`、`Pause`、`Run: Goto`、`Run: Follow`、`Run: Wait`、`Run: QrGoto`、`Run: QrDock`，以及结果 `Task success`、`Task failed`、`Task stop`、`Back to QR success`、`QR dock timeout`、`Go nearby QR code failed`。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `map_frame`、`base_frame` | `map`、`base_link` | 坐标系 |
| `controller_id` | 空 | 跟线用哪个控制器，launch 里是 `TrackPath` |
| `data_dir` | `~/xju_data` | 自己录的数据放在哪，下面有 `path/` 和 `map/` |
| `default_dir` | `xju_slam` 的 share 目录 | `data_dir` 里找不到时到这里找 |
| `free_cost` | `66` | 代价低于它才算能停的点 |
| `safe_distance` | `1.3` | 往前看多远有没有障碍，m |
| `wait_time` | `5.0` | 等多久再绕，s |
| `qr_frame` | `ar_marker_8` | 停靠哪个二维码 |
| `qr_distance` | `1.0` | 先停在二维码前多远，m |
| `ultra_distance` | `0.1` | 最后靠到多近，m |
| `dock_timeout` | `30.0` | 靠近阶段的超时，s |

### 路径文件
每行一个点：`x y yaw`，单位 m 和 rad。`EOP` 表示一条路径结束，一个文件里可以有多条，会依次走完。自带的几条在 `xju_slam/path/`，都是在 `simple` 地图上录的。

### 对应原工程
`pnc/src/state_machine.cpp`、`pnc/src/half_struct_planner.cpp`。`type`、`command` 的数值和原来一样。
