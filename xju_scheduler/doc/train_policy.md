## train_policy
用强化学习训练派活的网络。不用 ROS、PyTorch 和显卡，两个核的电脑大约 40 min。仓库里的 [policy.txt](../config/policy.txt) 就是用默认参数从头练出来的，扣的分是规则法的 0.80。

### 运行

```bash
ros2 run xju_scheduler train_policy --output ~/policy.txt
# 和规则法比一比
ros2 run xju_scheduler compare_policies ~/policy.txt load
# 用新的网络
ros2 launch xju_scheduler fleet_sim_launch.py policy:=net policy_file:=$HOME/policy.txt
```

每 25 轮在 1000 个没练过的日子里检查一次，比以前好就存下来，随时可以停。存的是最近十几轮的平均，比单独一轮的稳。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--output` | `policy.txt` | 存到哪里 |
| `--from` | 无 | 从这个网络接着练 |
| `--rounds` | 900 | 练几轮 |
| `--days` | 160 | 每轮多少天 |
| `--clone` | 40 | 先照规则法学几轮 |
| `--seed` | 1 | 随机种子 |
| `--rate` | 0.0006 | 学习率，慢慢减到十分之一 |
| `--entropy` | 0.01 | 鼓励多试的程度，慢慢减到 0 |
| `--tau` | 18000 | 看多远 s。改成 7200 就学不会提前充电 |

### 怎么练的
- 算法是 PPO。先照规则法学，再自己试：派得比预想的好以后就多这样派，差就少这样派
- 每个日子的机器人台数（1 到 4 台）、忙闲、楼里的人数、期限、电池大小、耗电都不一样，偶尔坏一台机器人、停一会儿电梯，免得只会应付一种情况。
  台数一定要都练到：只用 2 到 4 台练出来的网络，换成 1 台时扣的分比规则法多四成到一倍多。现在练的是 1 到 4 台，超过 4 台时 `task_scheduler_node` 自动改用规则法；要用更多台，先改 [world_sampler.hpp](../tools/world_sampler.hpp) 的 `sample` 和 [policy_net.hpp](../include/xju_scheduler/policy_net.hpp) 的 `TRAINED_ROBOTS`，再重新练
- 每一天扣的分除以规则法在同一天扣的分，忙的日子和闲的日子一样重要
- 网络很小，两层各 64 个，一共 7617 个数。给每一种能选的安排各打一个分，选最高的

### 什么时候要重新练
改了 [policy_net.hpp](../include/xju_scheduler/policy_net.hpp) 里输入的算法、[fleet_params.hpp](../include/xju_scheduler/fleet_params.hpp) 里扣分的办法，或者有了真的数据、发现仿真和真的差很多的时候。单元测试会检查仓库里带的网络是不是还比规则法好，改了输入却忘了重新练就不会通过。
