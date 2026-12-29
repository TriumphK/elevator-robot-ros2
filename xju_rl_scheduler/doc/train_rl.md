## train_rl
用强化学习训练派活的网络，算法见 [README](../README.md#算法)。不用 ROS、PyTorch 和显卡，两个核的电脑大约 50 min。仓库里的 [rl_v2.txt](../config/rl_v2.txt) 是用下面第一条命令，从第一版 [rl_v1.txt](../config/rl_v1.txt) 接着练出来的，扣的分是规则法的 0.73。

### 运行

```bash
C=$(ros2 pkg prefix --share xju_rl_scheduler)/config
ros2 run xju_rl_scheduler train_rl --from $C/rl_v1.txt --rounds 600 --days 120 --rate 0.0004 --entropy 0.005 --output ~/rl_new.txt
# 从头练：不写 --from，先照规则法学
ros2 run xju_rl_scheduler train_rl --output ~/rl_new.txt
# 和规则法比一比
ros2 run xju_rl_scheduler compare_policies ~/rl_new.txt load
# 用新的网络
ros2 launch xju_rl_scheduler rl_fleet_sim_launch.py policy_file:=$HOME/rl_new.txt
```

每 25 轮在 1000 个没练过的日子里检查一次，比以前好就存下来，随时可以停。存的是最近十几轮的平均，比单独一轮的稳。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--output` | `rl_policy.txt` | 存到哪里 |
| `--from` | 无 | 从这个网络接着练 |
| `--rounds` | 900 | 练几轮 |
| `--days` | 160 | 每轮多少天 |
| `--clone` | 40 | 先照规则法学几轮 |
| `--seed` | 1 | 随机种子 |
| `--rate` | 0.0006 | 学习率，慢慢减到十分之一 |
| `--entropy` | 0.01 | 鼓励多试的程度，慢慢减到 0 |
| `--tau` | 18000 | 看多远 s。改成 7200 就学不会提前充电 |

### 怎么练的
- 算法是 PPO。两个一样大的网络，一个派活，一个估计以后还要扣多少分，只有派活的要存下来
- 从头练时先照规则法学几轮，再自己试；从旧的网络接着练，就只让估分的网络先跟上 25 轮。第二版每轮 120 天，大约 11 万次决定，分成每 2048 次一批，反复用 4 遍
- 每一天扣的分除以规则法在同一天扣的分，忙的日子和闲的日子一样重要
- 每个日子的机器人台数（1 到 8 台）、一趟电梯能坐几台、忙闲、楼里的人数、期限、电池大小、耗电都不一样，偶尔坏一台机器人、停一会儿电梯，免得只会应付一种情况
- **台数一定要都练到**：只用 2 到 4 台练出来的网络，换成 1 台时扣的分比规则法多四成到一倍多；第一版只练过 1 到 4 台，换成 8 台时比规则法差得多。练哪些情况，在 `xju_scheduler` 的 [world_sampler.hpp](../../xju_scheduler/include/xju_scheduler/world_sampler.hpp) 的 `sample` 里改
- **机器人多了，两处要跟着改**，不然练到后面越来越差：算“比预想的好多少”时，至少往后看 40 min，不能只看固定的几十次决定；怎么派都忙不过来的日子差得特别多，把它们的影响截住

### 什么时候要重新练
改了 [rl_policy.hpp](../include/xju_rl_scheduler/rl_policy.hpp) 里输入的算法、`xju_scheduler` 的 [fleet_params.hpp](../../xju_scheduler/include/xju_scheduler/fleet_params.hpp) 里扣分的办法，或者有了真的数据、发现仿真和真的差很多的时候。单元测试会检查仓库里带的网络是不是还比规则法好，改了输入却忘了重新练就不会通过。
