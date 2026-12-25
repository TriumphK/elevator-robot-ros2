## servo_commands
把 `AckermannDriveStamped` 换算成每个轮子的转速和转角，发给控制器。`ackermann_control_launch.py`、`tricycle_control_launch.py` 已经启动它。

### 运行

```bash
# 阿克曼小车
ros2 run xju_simu servo_commands
# 三轮车
ros2 run xju_simu servo_commands --ros-args -p drive_type:=tricycle
```

### 话题

| 话题 | 类型 | 方向 |
| --- | --- | --- |
| `/ackermann_cmd_mux/output` | `ackermann_msgs/AckermannDriveStamped` | 订阅 |
| `/wheel_velocity_controller/commands` | `std_msgs/Float64MultiArray` | 发布，轮子转速 rad/s |
| `/steering_position_controller/commands` | `std_msgs/Float64MultiArray` | 发布，前轮转角 rad |

数组的顺序：阿克曼是左、右；三轮车只有前轮一个数。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `drive_type` | `ackermann` | `ackermann` 或 `tricycle` |
| `wheelbase` | `0.26` | 前后轴距，m |
| `wheel_radius` | `0.07` | 轮子半径，m |
| `rear_track` | `0.35` | 两个后轮的间距，m |
| `kingpin_width` | `0.25` | 两个前轮转向轴的间距，m |

### 换算关系
输入的速度是后轴中点的速度，转角是前轴中点的转角。
- 阿克曼：转弯时内侧轮转角大、速度低，外侧相反
- 三轮：前轮走的弧更长，转速要除以转角的余弦

### 对应原工程
`simu/script/servo_commands.py`。原来两个前轮转角相同、两个后轮速度相同，转弯时轮子会互相拖着滑，现在按几何关系分配。
