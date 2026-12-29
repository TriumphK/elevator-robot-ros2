## compare_policies
在快速仿真里把强化学习和别的派活办法放在一起比较，打印成表格。不用 ROS。

### 运行

```bash
P=$(ros2 pkg prefix --share xju_rl_scheduler)/config/rl_v2.txt
ros2 run xju_rl_scheduler compare_policies $P load          # 忙闲不同的 10 种情况，各 1000 天，两个核大约 3 min
ros2 run xju_rl_scheduler compare_policies $P change        # 和训练时不一样的情况
ros2 run xju_rl_scheduler compare_policies $P team          # 一趟电梯坐一台和坐两台，机器人从 2 台到 8 台
ros2 run xju_rl_scheduler compare_policies $P load 1000 100 # 再加上往前推演，只跑前 100 天，要很久
```

### 比哪几种

| 办法 | 怎么派 |
| --- | --- |
| 常见派法 | 急件先做，其余先来先做，派给最近的空闲机器人；低于 30% 去充电，没有活就回去充着 |
| 规则法 | 每件任务打一个分，挑最高的，见 [tune_rule.md](../../xju_scheduler/doc/tune_rule.md) |
| RL | 训练出来的网络，见 [train_rl.md](train_rl.md) |
| 往前推演 | 每次派活前，把每种安排在仿真里往后试 90 min，试 32 次，选平均扣分最少的 |

每种都跑同样的日子，这些日子调参和训练时都没有用过。“和规则法比”是同一天相减再平均，± 后面是 95% 的范围。

### 扣分

| 什么事 | 扣几分 |
| --- | --- |
| 任务晚了 | 每晚 1 min，急件 3 分、普通 1 分、不急的 0.5 分；一过时间先按晚了 3 min 算 |
| 让人多等 | 一个人因为机器人多花 1 min，1 分。和同一天没有机器人的电梯比出来的 |
| 电费 | 1 元 1 分 |
| 没电停在半路 | 100 分 |

想换一种看重的程度，改 `xju_scheduler` 的 [fleet_params.hpp](../../xju_scheduler/include/xju_scheduler/fleet_params.hpp) 里的 `DayParams`，再重新调参、重新训练。
