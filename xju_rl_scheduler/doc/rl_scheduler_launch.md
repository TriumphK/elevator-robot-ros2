## rl_scheduler_launch.py
启动强化学习的调度，配合 `xju_elevator` 的 [elevator_launch.py](../../xju_elevator/doc/elevator_launch.md) 使用。和 `xju_scheduler` 的 [scheduler_launch.py](../../xju_scheduler/doc/scheduler_launch.md) 二选一。

### 运行

```bash
# 终端 1：五层楼、电梯、乘客
ros2 launch xju_simu elevator_world_launch.py
# 终端 2：定位 + 导航 + 乘电梯
ros2 launch xju_elevator elevator_launch.py
# 终端 3：强化学习的调度，加一块仿真的电池，耗电和充电都快 20 倍
ros2 launch xju_rl_scheduler rl_scheduler_launch.py sim_battery:=true battery_faster:=20.0
# 终端 4：自动测试；自己提任务的命令见 task_scheduler_node.md
ros2 run xju_scheduler scheduler_trial.py
```

提任务、看进度和规则法完全一样，见 [task_scheduler_node.md](../../xju_scheduler/doc/task_scheduler_node.md#提任务)。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `policy_file` | `rl_v1.txt` | 用哪个网络，默认在 `config/` 下面找，也可以写完整路径 |
| `sim_battery`、`battery_faster`、`clock_start`、`building_file`、`use_sim_time` | | 和 [scheduler_launch.py](../../xju_scheduler/doc/scheduler_launch.md#参数) 一样 |
| `params_file` | `xju_scheduler/config/scheduler.yaml` | 机器人、充电桩、电池，和规则法用同一份 |

换成自己的楼和机器人，改的地方也一样，见 [scheduler_launch.md](../../xju_scheduler/doc/scheduler_launch.md#换成自己的楼和机器人)。
