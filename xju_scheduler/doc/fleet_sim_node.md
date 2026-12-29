## fleet_sim_node
代替几台真的机器人、一部电梯和坐电梯的人，不用 Gazebo 就能试 [task_scheduler_node](task_scheduler_node.md)，或者 `xju_rl_scheduler` 的 [rl_scheduler_node](../../xju_rl_scheduler/doc/rl_scheduler_node.md)。

### 运行
[fleet_sim_launch.py](fleet_sim_launch.md) 已经启动它。

### 做什么
- 每台机器人提供动作 `go_to_floor`，发布 `battery_state`、`elevator/floor_state` 和 `elevator/stage`，名字和真的一样。走路、进出电梯按时间算，用时取自 Gazebo 里 83 趟实测的中位数
- 一部电梯，人和机器人一起用：人先出先进，位置不够就等下一趟。一趟坐一台机器人，也可以改成两台，这时进出的用时是按“前一台停好，后一台才进”估的
- 人什么时候坐电梯、什么时候来任务，按 `seed` 随机生成。早上、中午、傍晚有高峰。任务自动交给调度
- 停在充电桩上就充电
- 发布 `/clock`，比真的快 `speed` 倍，所以别的节点要把 `use_sim_time` 设成 `true`

调规则、训练网络用的 [FleetSimulator](../include/xju_scheduler/fleet_simulator.hpp) 用的是同样的电梯、同样的人和任务，只是不经过 ROS，一天只要一两毫秒。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `speed` | 60.0 | 比真的快多少倍 |
| `seed` | 1 | 换一个数就是另外一天 |
| `tasks` | 180.0 | 平均一天多少件任务 |
| `population` | 300.0 | 楼里多少人 |
| `lift.robot_limit` | 1 | 一趟电梯最多坐几台机器人 |

其余的和 `task_scheduler_node` 用同一份 `config/fleet_sim.yaml`：楼层、机器人、充电桩、电池。
