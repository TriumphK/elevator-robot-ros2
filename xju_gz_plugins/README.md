## xju_gz_plugins
Gazebo Harmonic 的插件。现在只有一个：能载人载车的电梯。这个包没有可执行程序，也没有 launch，编译好、`source` 之后，场景文件里就能用。

### 电梯插件
`xju_elevator_system`，类名 `xju_gz_plugins::ElevatorSystem`。[xju_simu 的电梯场景](../xju_simu/doc/elevator_world_launch.md)用的就是它。

- 顺着一个方向依次停靠，到站开门，过一会儿关门，门口有东西挡着就重新打开，和普通电梯一样
- 每个物理步都按升降曲线给轿厢速度，加速度是连续的，车上的 IMU 能感受到真实的起步和停车
- 轿厢的地板带着车和人一起走

Gazebo 自带的 `gz-sim-elevator-system` 没有加速度的限制，也看不到升降过程中的速度，所以没有用它。

### 写在场景里

```xml
<plugin filename="xju_elevator_system" name="xju_gz_plugins::ElevatorSystem">
  <floor_heights>0 4.5 8.1 11.7 15.3</floor_heights>
  <start_floor>4</start_floor>
</plugin>
```

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `floor_heights` | `0 4.5 8.1` | 每层地面的高度 m |
| `start_floor` | 0 | 一开始停在哪一层，0 是最低一层 |
| `max_speed` | 1.0 | 最高速度 m/s |
| `max_acc` | 0.7 | 最大加速度 m/s² |
| `max_jerk` | 1.0 | 最大加加速度 m/s³ |
| `door_time` | 2.0 | 开门、关门要多久 s |
| `door_dwell` | 5.0 | 门开着等多久 s |
| `creep_speed`、`creep_time` | 0、0 | 停层前以多快的速度爬行、爬行多久 m/s、s。0 表示不爬行，双速梯大约是 0.2 和 1.5 |
| `door_travel` | 0.45 | 每扇门移动多远 m |
| `door_x`、`door_width` | 0.9、0.9 | 门的位置和宽度，判断门口有没有东西用 m |
| `curtain_depth` | 0.45 | 门口多厚的范围算被挡住 m |
| `curtain_models` | `xju` | 哪些模型会挡住门，空格隔开 |
| `topic` | `elevator_sim` | 话题的前缀 |

模型里要有这些关节：`lift`（轿厢，竖直方向），`cabin_door_left`、`cabin_door_right`，每层的 `landing_door_0_left`、`landing_door_0_right`……模型坐标系的原点是轿厢地面中心，x 轴朝门外。场景由 [make_elevator_world.py](../xju_simu/doc/make_elevator_world.md) 生成，不用自己写。

### 话题
Gazebo 的话题，`xju_simu` 的 `bridge_elevator.yaml` 把它们转到了 ROS：

| 话题 | ROS 类型 | 说明 |
| --- | --- | --- |
| `elevator_sim/press` | `std_msgs/Int32` | 按楼层，0 是最低一层。厅外叫梯和轿厢里按楼层都用它 |
| `elevator_sim/open_door` | `std_msgs/Empty` | 开门键 |
| `elevator_sim/close_door` | `std_msgs/Empty` | 关门键 |
| `elevator_sim/creep` | `ros_gz_interfaces/Float32Array` | 改 `creep_speed`、`creep_time`，从下一趟开始 |
| `elevator_sim/state` | `ros_gz_interfaces/Float32Array` | 高度、速度、门开了多少（0 到 1）、楼层、状态、门口有没有东西 |

状态：0 停着、1 正在开门、2 门开着、3 正在关门、4 准备起步、5 在升降、6 刚停下。

```bash
# 自己按电梯
ros2 topic pub --once /elevator_sim/press std_msgs/msg/Int32 "{data: 1}"
ros2 topic echo /elevator_sim/state
# 换成双速梯：停层前以 0.2 m/s 爬行 1.5 s
ros2 topic pub --once /elevator_sim/creep ros_gz_interfaces/msg/Float32Array "{data: [0.2, 1.5]}"
```

### 编译和测试
控制逻辑和升降曲线在 `elevator_core.hpp`，不依赖 Gazebo，有单元测试：

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select xju_gz_plugins
colcon test --packages-select xju_gz_plugins && colcon test-result --verbose
```

插件的位置登记在 `package.xml` 里，用 `ros_gz_sim` 的 launch 启动 Gazebo 时会自动找到。Gazebo 提示找不到 `xju_elevator_system`，多半是没有 `source install/setup.bash`；直接用 `gz sim` 命令打开场景时，要自己设置：

```bash
export GZ_SIM_SYSTEM_PLUGIN_PATH=$(ros2 pkg prefix xju_gz_plugins)/lib/xju_gz_plugins
```
