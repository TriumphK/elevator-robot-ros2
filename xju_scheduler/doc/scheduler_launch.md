## scheduler_launch.py
启动调度，配合 `xju_elevator` 的 [elevator_launch.py](../../xju_elevator/doc/elevator_launch.md) 使用。

### 运行

```bash
# 终端 1：五层楼、电梯、乘客
ros2 launch xju_simu elevator_world_launch.py
# 终端 2：定位 + 导航 + 乘电梯
ros2 launch xju_elevator elevator_launch.py
# 终端 3：调度，加一块仿真的电池，耗电和充电都快 20 倍
ros2 launch xju_scheduler scheduler_launch.py sim_battery:=true battery_faster:=20.0
# 终端 4：提任务，见 task_scheduler_node.md；或者跑自动测试
ros2 run xju_scheduler scheduler_trial.py
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `policy` | `rule` | 派活的办法：`rule` 是规则，`net` 是训练出来的网络，最多 4 台机器人 |
| `policy_file` | `policy.txt` | 用哪个网络，默认在 `config/` 下面找，也可以写完整路径 |
| `sim_battery` | `false` | 是否启动仿真的电池。真的机器人自己发布 `/battery_state`，不用它 |
| `battery_faster` | 1.0 | 仿真的电池，耗电和充电比真的快多少倍。真的机器人不要改 |
| `clock_start` | -1.0 | 仿真时刻 0 当作几点，小于 0 用电脑的时间 |
| `building_file` | `xju_elevator/config/elevator.yaml` | 楼层和电梯 |
| `params_file` | `config/scheduler.yaml` | 机器人、充电桩、电池、默认的期限 |
| `use_sim_time` | `true` | 真的机器人改成 `false` |

### 换成自己的楼和机器人
改 [config/scheduler.yaml](../config/scheduler.yaml)：

1. `robots`：每台一个名字。几台时，每台的程序都放在自己的命名空间里，TF 也要分开；电梯那边一次只接待一台
2. `charger_floor`、`charger_poses`：充电桩在哪一层、每个的位置。`parking_pose` 是给别人腾地方时去哪里
3. `battery`：容量、走路和停着各耗多少电、充电多快。先让机器人空跑半天量一量，差太多会估错还能不能做完
4. `walk_speed`：估算走路要多久用的平均速度，把绕路也算进去
5. `wait_profile`：平时每个时段等电梯多久。不知道就先不改，填上 `profile_file` 让它自己学

机器人要发布 `/battery_state`（`sensor_msgs/BatteryState`，`percentage` 是 0 到 1）。走到充电桩的位置以后怎么对准、怎么插上，由机器人自己的回充程序负责，这里只把它送到 `charger_poses`。
