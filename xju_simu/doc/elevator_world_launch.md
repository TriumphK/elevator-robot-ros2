## elevator_world_launch.py
五层楼加一部电梯，还有几位来来往往的乘客。电梯能和机器人通信，机器人自己叫电梯、选楼层。传感器数据和通信都经过故障注入节点，可以随时让某一样坏掉。配合 [xju_elevator](../../xju_elevator/README.md) 使用。

### 运行

```bash
# 终端 1
ros2 launch xju_simu elevator_world_launch.py
# 终端 2：定位、导航、乘电梯
ros2 launch xju_elevator elevator_launch.py
```

电脑慢时不开界面，再把相机帧率调低：

```bash
ros2 launch xju_simu elevator_world_launch.py gui:=false camera_rate:=2
```

试试别的场面、别的办法：

```bash
# 没有乘客
ros2 launch xju_simu elevator_world_launch.py scene:=empty
# 机器人有机械臂，和电梯通信断了就自己按按钮
ros2 launch xju_simu elevator_world_launch.py arm:=true
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `x_pos` | `0.0` | 小车初始位置，单位 m |
| `y_pos` | `0.0` | 同上 |
| `z_pos` | `0.07` | 一楼。二到五楼是 4.57、8.17、11.77、15.37，同时要改 `elevator_launch.py` 的 `initial_floor` 和 `map`。`arm:=true` 或者有乘客时要从一楼出发，这些节点不知道机器人一开始在几楼 |
| `gui` | `true` | `false` 时不开界面 |
| `camera_rate` | `5` | 相机帧率 Hz，电脑慢就调小 |
| `scene` | `everyday` | 乘客怎么走，[有哪些场面](elevator_passenger_node.md#换场面)，`empty` 是没有人 |
| `arm` | `false` | 是否启动代替机械臂的节点 [button_arm_node](button_arm_node.md) |
| `miss_every` | `0` | 机械臂每隔几次按空一次，用来检查重试，0 是不会按空 |
| `attendant` | `false` | 是否启动代按电梯的调度员 [elevator_attendant_node](elevator_attendant_node.md)，机器人不能自己操作电梯时才用 |

### 场景

| | 一楼 F1 | 二楼 F2 | 三楼 F3 | 四楼 F4 | 五楼 F5 |
| --- | --- | --- | --- | --- | --- |
| 地面高度 | 0 m | 4.5 m | 8.1 m | 11.7 m | 15.3 m |
| 大厅 | 9 m × 10 m | 布置和一楼不同 | 又一种布置 | 和三楼完全一样 | 又一种布置 |
| 标签 | 正对电梯门，1 号 | 2 号 | 3 号 | 4 号 | 5 号 |

- 三楼、四楼是标准层，只有标签不一样，激光分不出来，用来检查会不会认错楼层
- 轿厢内部 1.6 m × 1.6 m，门宽 0.9 m。后壁贴着 0 号标签，现在没有用到
- 电梯最高 1 m/s，加速度 0.7 m/s²，门开着等 5 s，门口有东西就不关。一开始停在五楼
- 厅门旁边、轿厢侧壁上有按钮面板，只有模型，按不按由程序决定
- 乘客最多 4 位，见 [elevator_passenger_node](elevator_passenger_node.md)

![电梯场景](../../doc/images/elevator_world.jpg)

各层的地图在 `xju_slam/map/elevator_f1.yaml` 到 `elevator_f5.yaml`，和场景用同一份数据生成。五张地图的坐标系故意不一样，和真实的楼里分别建图时相同。想改布置，见 [make_elevator_world.py](make_elevator_world.md)。

### 自己按电梯

```bash
ros2 topic pub --once /elevator_sim/press std_msgs/msg/Int32 "{data: 1}"    # 二楼，0 是最低一层
ros2 topic pub --once /elevator_sim/open_door std_msgs/msg/Empty
ros2 topic echo /elevator_sim/state
```

话题的说明见 [xju_gz_plugins](../../xju_gz_plugins/README.md#话题)。

### 话题
和其他场景不同，仿真的原始数据在 `/sim/` 下面，经过 [sensor_fault_node](sensor_fault_node.md) 再发给机器人：

| 仿真 | 机器人收到的 | 类型 |
| --- | --- | --- |
| `/sim/scan` | `/scan_front` | `sensor_msgs/LaserScan` |
| `/sim/vlp_points` | `/vlp_points` | `sensor_msgs/PointCloud2` |
| `/sim/camera_front/...` | `/camera_front/image`、`/camera_front/depth/image`、`/camera_front/camera_info` | `sensor_msgs/Image` 等，480×270 |
| `/sim/camera_back/...` | `/camera_back/image`、`/camera_back/depth/image`、`/camera_back/camera_info` | 同上，装在背面，左右看得到 87°，朝下 15°。[倒着进轿厢](../../xju_elevator/doc/elevator_coordinator_node.md#倒着进) 时才用，没有人订阅就不渲染 |
| `/sim/imu` | `/imu` | `sensor_msgs/Imu` |
| `/sim/air_pressure` | `/air_pressure` | `sensor_msgs/FluidPressure` |
| `/sim/wheel_odom` | `/odom` 和 TF | `nav_msgs/Odometry`，由轮速推算，有误差 |
| `/sim/ultra_left_front` 等 4 个 | `/ultra_left_front` 等 | `sensor_msgs/Range` |
| `/sim/lift_states` | `/lift_states` | `rmf_lift_msgs/LiftState`，电梯报告的状态 |
| `/sim/lift_requests` | `/lift_requests` | `rmf_lift_msgs/LiftRequest`，方向相反，由机器人发给电梯 |

`/sim/odom` 是真实位置，只给测试脚本、乘客、代替机械臂的节点这些仿真里的程序用，机器人不用它。

### 启动的节点
- [gz_world_launch.py](gz_world_launch.md) 里的那些
- `camera_bridge`：单独转发相机，图像大，和激光放在一起会互相影响
- [`sensor_fault`](sensor_fault_node.md)、[`elevator_server`](elevator_server_node.md)、[`elevator_passenger`](elevator_passenger_node.md)
- [`button_arm`](button_arm_node.md)、[`elevator_attendant`](elevator_attendant_node.md)，默认不启动
- `set_pose_bridge`：移动乘客的模型用

### 常见问题
- **小车到了候梯点，电梯一直不来**：看 `elevator_server` 有没有启动，`/lift_states` 有没有数据
- **实时率很低**：五层楼加三种要渲染的传感器，没有显卡时大约 0.5 到 0.9。先关界面，再把 `camera_rate` 调成 2
- **提示找不到 `xju_elevator_system`**：没有编译 `xju_gz_plugins`，或者没有 `source install/setup.bash`
