## elevator_world_launch.py
三层楼加一部电梯，带一位代按电梯的“调度员”和两位乘客。机器人所有的传感器数据都经过故障注入节点，可以随时让某个传感器坏掉。配合 [xju_elevator](../../xju_elevator/README.md) 使用。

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

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `x_pos` | `0.0` | 小车初始位置，单位 m |
| `y_pos` | `0.0` | 同上 |
| `z_pos` | `0.07` | 一楼。二楼是 4.57，三楼是 8.17，同时要改 `elevator_launch.py` 的 `initial_floor` 和 `map` |
| `gui` | `true` | `false` 时不开界面 |
| `camera_rate` | `5` | 相机帧率 Hz，电脑慢就调小 |
| `attendant` | `true` | 是否启动调度员。`false` 时要自己按电梯 |
| `passengers` | `true` | 乘客会不会走动。`false` 时他们一直站在原地，乘客 1 站在轿厢里，会挡住机器人 |

### 场景

| | 一楼 F1 | 二楼 F2 | 三楼 F3 |
| --- | --- | --- | --- |
| 地面高度 | 0 m | 4.5 m | 8.1 m |
| 大厅 | 9 m × 10 m，三层布置不一样 | 同左 | 同左 |
| 标签 | 正对电梯门，1 号 | 2 号 | 3 号 |

- 轿厢内部 1.6 m × 1.6 m，门宽 0.9 m。后壁贴着 0 号标签，现在没有用到
- 电梯最高 1 m/s，加速度 0.7 m/s²，门开着等 5 s，门口有东西就不关。一开始停在三楼
- 调度员没有模型，只在后台按按钮，见 [elevator_attendant_node](elevator_attendant_node.md)
- 乘客 1 一开始在三楼的轿厢里，坐到一楼出来；乘客 2 在二楼上来，坐到三楼，见 [elevator_passenger_node](elevator_passenger_node.md)

![电梯场景](../../doc/images/elevator_world.jpg)

各层的地图在 `xju_slam/map/elevator_f1.yaml` 到 `elevator_f3.yaml`，和场景用同一份数据生成。三张地图的坐标系故意不一样，和真实的楼里分别建图时相同。想改布置，见 [make_elevator_world.py](make_elevator_world.md)。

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
| `/sim/imu` | `/imu` | `sensor_msgs/Imu` |
| `/sim/air_pressure` | `/air_pressure` | `sensor_msgs/FluidPressure` |
| `/sim/wheel_odom` | `/odom` 和 TF | `nav_msgs/Odometry`，由轮速推算，有误差 |
| `/sim/ultra_left_front` 等 4 个 | `/ultra_left_front` 等 | `sensor_msgs/Range` |

`/sim/odom` 是真实位置，只给测试脚本、调度员和乘客用，机器人不用它。

### 启动的节点
- [gz_world_launch.py](gz_world_launch.md) 里的那些
- `camera_bridge`：单独转发相机，图像大，和激光放在一起会互相影响
- `sensor_fault`、`elevator_attendant`、`elevator_passenger`
- `set_pose_bridge`：移动乘客的模型用

### 常见问题
- **小车没有动，终端里一直提示请人按电梯**：看 `elevator_attendant` 有没有启动
- **实时率很低**：三层楼加三种要渲染的传感器，没有显卡时大约 0.5 到 0.9。先关界面，再把 `camera_rate` 调成 2
- **提示找不到 `xju_elevator_system`**：没有编译 `xju_gz_plugins`，或者没有 `source install/setup.bash`
