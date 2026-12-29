## fleet_sim_launch.py
三台虚拟的机器人在五层楼里工作一天，按规则派活，不用 Gazebo，十几分钟跑完。用来看调度怎么派活，或者改了调度以后先试一遍。

### 运行

```bash
ros2 launch xju_scheduler fleet_sim_launch.py
# 换一天，任务多一些
ros2 launch xju_scheduler fleet_sim_launch.py seed:=2 tasks:=230.0
# 看进度和电量
ros2 topic echo /scheduler/state --once
```

一天从 7:30 到 20:00。结束时 `fleet_sim_node` 打印三种任务各有多少准时、机器人坐了几次电梯、电梯一共跑了几趟、让人一共多等了多久。想看强化学习在同一天做得怎样，用 [rl_fleet_sim_launch.py](../../xju_rl_scheduler/doc/rl_fleet_sim_launch.md)，`seed` 一样就是同一天。

### 六台机器人，一趟电梯坐两台
机器人多了，电梯一次只坐一台，它们会在电梯口排长队。`robot_limit:=2` 让两台坐同一趟，改成 1 再跑一遍就是同一天一台一台坐：

```bash
P=$(ros2 pkg prefix --share xju_scheduler)/config/fleet_sim_6robots.yaml
ros2 launch xju_scheduler fleet_sim_launch.py params_file:=$P tasks:=360.0 robot_limit:=2
```

只有虚拟的机器人能这样坐，真的乘梯程序还不会，见 [README](../README.md#一趟电梯坐两台)。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `speed` | 60.0 | 比真的快多少倍。电脑慢就调小 |
| `seed` | 1 | 换一个数就是另外一天 |
| `tasks` | 180.0 | 平均一天多少件任务 |
| `robot_limit` | 1 | 一趟电梯最多坐几台机器人 |
| `params_file` | `config/fleet_sim.yaml` | 楼层、机器人、充电桩。六台机器人的是 `config/fleet_sim_6robots.yaml` |

用到的节点：[fleet_sim_node](fleet_sim_node.md)、[task_scheduler_node](task_scheduler_node.md)。
