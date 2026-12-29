## rl_scheduler_node
用强化学习给机器人派活、安排充电。

### 运行
[rl_scheduler_launch.py](rl_scheduler_launch.md) 已经启动它。不用 Gazebo 先看看它怎么工作，用 [rl_fleet_sim_launch.py](rl_fleet_sim_launch.md)。

### 和 task_scheduler_node 的区别
只有选哪一种安排不一样：[task_scheduler_node](../../xju_scheduler/doc/task_scheduler_node.md) 按规则打分，它用网络打分，[网络看得到什么](../README.md#算法)。

别的都一样，也是同一份代码：怎么提任务、什么时候派活、电量底线、出了问题怎么办、话题和服务的名字，都看 [task_scheduler_node.md](../../xju_scheduler/doc/task_scheduler_node.md)。所以两个不能同时启动。

用起来会看到两点不同：
- 不急的任务放得更久，等顺路、电梯空的时候再做，赶在期限以前做完。想早点做完，就把 `due` 填短
- 没有活的时候不马上回去充电，停在最后干活的地方等，电量低了才回去

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `policy_file` | `rl_v2.txt` | 用哪个网络，默认在 `config/` 下面找，也可以写完整路径 |

其余的在 `xju_scheduler` 的 [scheduler.yaml](../../xju_scheduler/config/scheduler.yaml) 里。

网络读不了，会自动改用规则法，日志里报错。第一版的 `rl_v1.txt` 只练过 4 台以内，超过 4 台时也改用规则法。`/scheduler/state` 里的 `policy` 是现在用的办法：`rl` 或者 `rule`。
