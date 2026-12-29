## fleet_sim_launch.py
三台虚拟的机器人在五层楼里工作一天，不用 Gazebo，十几分钟跑完。用来看调度怎么派活，或者改了调度以后先试一遍。

### 运行

```bash
ros2 launch xju_scheduler fleet_sim_launch.py
# 换成训练出来的网络、换一天、任务多一些
ros2 launch xju_scheduler fleet_sim_launch.py policy:=net seed:=2 tasks:=230.0
# 看进度和电量
ros2 topic echo /scheduler/state --once
```

一天从 7:30 到 20:00。结束时 `fleet_sim_node` 打印三种任务各有多少准时、机器人坐了几趟电梯、让人一共多等了多久。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `policy` | `rule` | 派活的办法：`rule` 或者 `net` |
| `policy_file` | `policy.txt` | 用哪个网络，默认在 `config/` 下面找，也可以写完整路径 |
| `speed` | 60.0 | 比真的快多少倍。电脑慢就调小 |
| `seed` | 1 | 换一个数就是另外一天 |
| `tasks` | 180.0 | 平均一天多少件任务 |
| `params_file` | `config/fleet_sim.yaml` | 楼层、机器人、充电桩 |

用到的节点：[fleet_sim_node](fleet_sim_node.md)、[task_scheduler_node](task_scheduler_node.md)。
