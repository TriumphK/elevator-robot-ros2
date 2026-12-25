## twist_to_ackermann
把 `cmd_vel` 转成 `AckermannDriveStamped`，导航控制阿克曼、三轮车时用。`ackermann_control_launch.py`、`tricycle_control_launch.py` 已经启动它。

### 运行

```bash
ros2 run xju_simu twist_to_ackermann --ros-args -p use_sim_time:=true
```

### 话题

| 话题 | 类型 | 方向 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | 订阅 |
| `/ackermann_cmd_mux/output` | `ackermann_msgs/AckermannDriveStamped` | 发布 |

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `wheelbase` | `0.26` | 前后轴距，m |
| `max_steering_angle` | `0.6` | 转角限幅，rad |
| `cmd_angle_instead_rotvel` | `false` | `true` 时把 `angular.z` 直接当成前轮转角 |

转角 = atan(轴距 × 角速度 / 线速度)。线速度接近 0 时没法原地转向，把轮子回正。

原来的 TEB 开了 `cmd_angle_instead_rotvel`，`angular.z` 本身就是转角；Nav2 的控制器给的是车身角速度，所以默认要换算。

### 试一下

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.5}}"
ros2 topic echo /ackermann_cmd_mux/output --once     # steering_angle 约 0.254
```

### 对应原工程
`simu/script/transform.py`
