## rl_fleet_sim_launch.py
强化学习给三台虚拟的机器人派活，在五层楼里工作一天，不用 Gazebo，十几分钟跑完。

### 运行

```bash
ros2 launch xju_rl_scheduler rl_fleet_sim_launch.py
# 换一天，任务多一些
ros2 launch xju_rl_scheduler rl_fleet_sim_launch.py seed:=2 tasks:=230.0
# 同一天换成规则法，比一比最后打印的结果
ros2 launch xju_scheduler fleet_sim_launch.py seed:=2 tasks:=230.0
```

六台机器人、一趟电梯坐两台，加的参数和规则法一样：

```bash
P=$(ros2 pkg prefix --share xju_scheduler)/config/fleet_sim_6robots.yaml
ros2 launch xju_rl_scheduler rl_fleet_sim_launch.py params_file:=$P tasks:=360.0 robot_limit:=2
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `policy_file` | `rl_v2.txt` | 用哪个网络，默认在 `config/` 下面找，也可以写完整路径 |
| `speed`、`seed`、`tasks`、`robot_limit`、`params_file` | | 和 [fleet_sim_launch.py](../../xju_scheduler/doc/fleet_sim_launch.md#参数) 一样 |

用到的节点：`xju_scheduler` 的 [fleet_sim_node](../../xju_scheduler/doc/fleet_sim_node.md)，[rl_scheduler_node](rl_scheduler_node.md)。
