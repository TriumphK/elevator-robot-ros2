## elevator_passenger_node
仿真里的两位乘客，用来检查机器人会不会礼让。

### 运行
[elevator_world_launch.py](elevator_world_launch.md) 已经启动它。单独运行：

```bash
ros2 run xju_simu elevator_passenger_node --ros-args -p use_sim_time:=true
```

需要 `/world/default/set_pose` 服务，由 `ros_gz_bridge` 提供。

### 做什么
- 乘客 1 一开始在三楼的轿厢里。机器人在一楼叫电梯，门开了他先出来
- 乘客 2 在二楼等电梯。机器人从一楼上三楼时，电梯在二楼停一下，他走进来，到三楼先出去
- 走路时离机器人太近就停下，等机器人让开
- 各走一遍就不再动。想再来一遍，重新启动场景

他们只是会移动的圆柱体，激光和相机都看得见。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `world` | `default` | Gazebo 场景的名字 |
| `floor_heights` | `[0.0, 4.5, 8.1]` | 每层地面的高度 m |
| `cabin_center` | `[8.0, 0.0]` | 轿厢中心，世界坐标 |
| `cabin_size` | 1.6 | 轿厢边长 m |
| `speed` | 0.8 | 走路的速度 m/s |
| `keep_distance` | 0.55 | 和机器人至少离多远 m |

### 话题
订阅 `/elevator_sim/state`、`/sim/odom`，发布 `/elevator_sim/press`（乘客 2 会按楼层），调用服务 `/world/default/set_pose` 移动模型。
