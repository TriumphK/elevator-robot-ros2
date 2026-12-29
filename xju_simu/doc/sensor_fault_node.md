## sensor_fault_node
故障注入。仿真的传感器数据、和电梯的通信都在 `/sim/` 下面，经过这个节点再到机器人，平时照样转发，需要时让某一样坏掉。

### 运行
[elevator_world_launch.py](elevator_world_launch.md) 已经启动它。单独运行：

```bash
ros2 run xju_simu sensor_fault_node --ros-args -p use_sim_time:=true
```

### 让传感器出故障

```bash
# 二维激光断流
ros2 service call /set_fault xju_interfaces/srv/SetFault "{sensor: laser, mode: drop}"
# 气压计每秒漂 5 Pa
ros2 service call /set_fault xju_interfaces/srv/SetFault "{sensor: barometer, mode: drift, value: 5.0}"
# 气压像在昆明一样低
ros2 service call /set_fault xju_interfaces/srv/SetFault "{sensor: barometer, mode: scale, value: 0.8}"
# 和电梯的通信断开
ros2 service call /set_fault xju_interfaces/srv/SetFault "{sensor: lift, mode: drop}"
# 电梯报告的楼层一直高一层
ros2 service call /set_fault xju_interfaces/srv/SetFault "{sensor: lift, mode: bias, value: 1.0}"
# 全部恢复
ros2 service call /set_fault xju_interfaces/srv/SetFault "{sensor: all, mode: none}"
```

`sensor`：`laser`、`lidar3d`、`camera`、`back_camera`（后相机）、`imu`、`barometer`、`odom`、`ultrasonic`，还有 `lift` 是和电梯的通信，`all` 表示全部。可以同时让几样坏掉。

| `mode` | 效果 |
| --- | --- |
| `none` | 恢复正常 |
| `drop` | 不再有数据。里程计的 TF 也跟着断；`lift` 是两个方向都断 |
| `freeze` | 一直重复最后一帧，时间戳照常更新，驱动卡死时就是这样。`lift` 里面的 `lift_time` 也不变 |
| `block` | 被挡住：激光全是 0.05 m，点云是空的，图像全黑 |
| `bias` | 读数加上 `value`：激光、超声波是距离，IMU 是竖直方向的加速度，气压计是气压，里程计是线速度，`lift` 是报告的楼层 |
| `drift` | 读数每秒加 `value`，越来越大 |
| `noise` | 加上标准差为 `value` 的噪声 |
| `scale` | 读数乘上 `value`。气压计乘 0.8 就像在昆明，气压低，每升高 1 m 降得也少 |

`camera`、`back_camera` 同时影响彩色图和深度图，`bias`、`drift`、`noise`、`scale` 对它们没有作用，`scale` 对 `lift` 也没有作用。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `odom_frame` | `odom` | 里程计坐标系，发布 TF 用 |
| `base_frame` | `base_link` | 车体坐标系 |
| `depth_noise` | 0.003 | 深度图的噪声，按距离的比例。Gazebo 的深度图没有噪声，停着时一直一模一样，会被当成卡死 |

### 话题
对应关系见 [elevator_world_launch.py](elevator_world_launch.md#话题)。相机和超声波没有人订阅时不转发，Gazebo 也就不渲染，仿真能快一些。
