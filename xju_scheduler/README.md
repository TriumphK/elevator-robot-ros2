## xju_scheduler
调度功能包：给一台或者几台机器人派活、安排充电。它决定哪台做哪件、先做哪件、什么时候去充电；怎么走、怎么坐电梯，还是每台机器人自己的 [xju_elevator](../xju_elevator/README.md) 负责。

派活按调好的规则。[xju_rl_scheduler](../xju_rl_scheduler/README.md) 是单独的另一种算法，用强化学习派活。两个包提供一样的服务和话题，**二选一，不要同时启动**。

### 快速开始

```bash
# 不用 Gazebo：三台虚拟的机器人在五层楼里工作一天，十几分钟跑完
ros2 launch xju_scheduler fleet_sim_launch.py
# 看进度和电量
ros2 topic echo /scheduler/state
```

在 Gazebo 里让一台机器人按调度干活：

```bash
# 终端 1：五层楼、电梯、乘客
ros2 launch xju_simu elevator_world_launch.py
# 终端 2：定位 + 导航 + 乘电梯
ros2 launch xju_elevator elevator_launch.py
# 终端 3：调度，加一块仿真的电池
ros2 launch xju_scheduler scheduler_launch.py sim_battery:=true battery_faster:=20.0
# 终端 4：从三楼取一件，送到五楼
ros2 service call /scheduler/add_task xju_interfaces/srv/AddTask "{name: 文件, urgency: 1,
  from_floor: F3, from_pose: {x: 3.4, y: -4.9, yaw: 2.1}, to_floor: F5, to_pose: {x: 0.5, y: 2.0, yaw: 0.0}}"
```

### 文件

| 文件 | 作用 | 说明 |
| --- | --- | --- |
| `scheduler_launch.py` | 启动调度，配合 `elevator_launch.py` 用 | [说明](doc/scheduler_launch.md) |
| `fleet_sim_launch.py` | 三台虚拟的机器人工作一天，不用 Gazebo | [说明](doc/fleet_sim_launch.md) |
| `task_scheduler_node` | 收任务、按规则派活、安排充电、报进度 | [说明](doc/task_scheduler_node.md) |
| `fleet_sim_node` | 虚拟的机器人、电梯和坐电梯的人 | [说明](doc/fleet_sim_node.md) |
| `scheduler_trial.py` | 在 Gazebo 里自动测试 | [说明](doc/scheduler_trial.md) |
| `tune_rule` | 调规则的几个数 | [说明](doc/tune_rule.md) |

`include/xju_scheduler/` 里除了 `rule_policy.hpp`、`rollout_policy.hpp`，都和派活的办法无关，`xju_rl_scheduler` 也用它们：

| 文件 | 内容 |
| --- | --- |
| `task_scheduler.hpp` | 节点的主体：收任务、盯着机器人一步一步做完、出了问题怎么办 |
| `fleet_scheduler.hpp` | 记住每台机器人在哪、多少电、在做什么，该派活时问一次派活的办法。不依赖 ROS |
| `fleet_view.hpp` | 列出能选的安排，估计每一种要多久、用多少电，守住电量底线 |
| `fleet_simulator.hpp`、`lift_model.hpp`、`day_scenario.hpp`、`world_sampler.hpp` | 快速仿真：一部电梯、坐电梯的人、任务，一天只要一两毫秒 |
| `rule_policy.hpp` | 规则法，还有用来对照的常见派法 |
| `rollout_policy.hpp` | 往前推演，只用来比较 |

### 每次怎么决定
1. 有机器人空出来，或者来了新任务，就问一次：这台机器人现在做什么
2. 先列出能选的：做某一件任务、去充电、先等着。做完以后电量回不到充电桩的，不列出来，所以不管用哪种办法派活，都不会没电停在半路
3. 给每件任务打分：急的、快来不及的、不用多坐电梯的分高，挑最高的做；没有活就去充电

### 效果
在快速仿真里，三台机器人、每天 180 件任务，1000 天平均下来，和常见派法比。常见派法是急件先做、其余先来先做、派给最近的空闲机器人、电量低于 30% 才去充电。

| | 常见派法 | 规则法 |
| --- | --- | --- |
| 平均一天扣几分 | 540 | 283 |
| 机器人坐几趟电梯 | 303 | 243 |
| 坐电梯的人因为机器人一共多等 | 333 min | 255 min |
| 急件准时 | 86.3% | 93.4% |
| 普通任务准时 | 94.8% | 99.8% |

任务晚了、机器人占电梯让人多等、电费都要扣分。怎么扣、别的情况、和强化学习比，见 [xju_rl_scheduler](../xju_rl_scheduler/README.md#效果)。

### 一趟电梯坐两台
机器人多了，电梯一次只坐一台，它们自己会在电梯口排长队。`robot_limit` 改成 2，两台可以坐同一趟：

- 人先出先进，还有位置机器人才进。一台占 4 个人的位置，人多的时候自然只进得了一台
- 同一层等着、去同一个方向的一起上；半路还有位置，也可以再上来一台
- 不专门等队友，电梯来了谁在就谁上

在快速仿真里和一趟一台比，同样的 1000 天，派活都用规则法。箭头前面是一趟一台，后面是一趟两台：

| 机器人，每天约几件任务 | 平均一天扣几分 | 机器人每次等电梯 | 急件准时 | 让人一共多等 | 电梯跑几趟 |
| --- | --- | --- | --- | --- | --- |
| 2 台，120 件 | 188 → 189（+0.7%） | 28 → 26 s | 91.7% → 91.7% | 162 → 164 min | 163 → 159 |
| 3 台，180 件 | 283 → 285（+0.6%） | 36 → 32 s | 93.4% → 94.5% | 255 → 262 min | 243 → 228 |
| 4 台，240 件 | 400 → 401（+0.4%） | 47 → 39 s | 92.3% → 94.5% | 353 → 369 min | 314 → 285 |
| 5 台，300 件 | 550 → 543（−1.3%） | 62 → 47 s | 88.8% → 92.9% | 458 → 489 min | 391 → 341 |
| 6 台，360 件 | 748 → 711（−5.0%） | 81 → 59 s | 83.2% → 89.8% | 558 → 608 min | 455 → 382 |
| 8 台，480 件 | 1641 → 1213（−26%） | 134 → 90 s | 67.7% → 80.1% | 740 → 865 min | 573 → 448 |

![一趟一台和一趟两台](../doc/images/team_ride.png)

- **机器人越多越有用**。4 台以内总分没有变化；6 台少扣 5%，8 台少扣 26%。少扣的都来自任务更准时：机器人自己少排队
- **坐电梯的人没有少等，反而多等了一点**。机器人让人多等，八成是它进出门慢造成的：把进出门的时间当成 0 再算，三台时多等的从 255 min 降到 51 min。两台一起坐省不掉这段时间，还多占位置
- **专门等队友没有用**。到了电梯口等 30、60、120 s，等从别的层过来、路过这里的队友，派活时给能一起坐的任务加分，都试过，扣的分和不等差不到 1%

```bash
# 六台虚拟的机器人，一趟坐两台。robot_limit:=1 就是同一天一台一台坐
P=$(ros2 pkg prefix --share xju_scheduler)/config/fleet_sim_6robots.yaml
ros2 launch xju_scheduler fleet_sim_launch.py params_file:=$P tasks:=360.0 robot_limit:=2
```

**现在只有虚拟的机器人能这样坐**。真的机器人怎么进出电梯由 [xju_elevator](../xju_elevator/README.md) 管，它还只会一台一台坐，所以 `config/scheduler.yaml` 里的 `robot_limit` 先不要改。要让两台真的坐同一趟，还要做：

- 两台之间能通信。现在电梯被一台占着时，别的机器人的请求电梯不理
- 定好谁操作电梯、进出的先后、各站哪里，还要给人留出路；不能把队友当成乘客，等它让路
- 在 Gazebo 里放两台机器人，有人、没人的情况都跑一遍

### 还没有做的
- 这些数都来自快速仿真。电梯的用时是在 Gazebo 里量的，人坐电梯的规律来自公开的调查；任务多少、机器人耗电是估的。真的楼里会差多少，要接上以后记几周数据才知道
- 几台机器人一起，只在快速仿真和虚拟机器人里跑过；Gazebo 里只有一台。一趟坐两台，真的乘梯程序还不会
- 快速仿真里，机器人进出电梯的用时还是正着进时量的（进 12.5 s，门再开 5 s，出 5.7 s）。现在默认[倒着进](../xju_elevator/README.md#倒着进)，每趟少占 3.8 s，照这个再算，三台时让人多等的从 255 min 降到 215 min，扣的分从 283 降到 237；六台时从 558 min 降到 465 min，从 748 降到 588；用[强化学习](../xju_rl_scheduler/README.md)派活，三台从 197 min 降到 166 min，六台从 402 min 降到 329 min。上面的表都没有重算
- 机器人在走廊里互相让路不归它管
- 省电费不是重点：一台机器人充满一次不到 1 度电，三台一天的电费一两元

### 参考
- 办公楼什么时候坐电梯的人多：[Designing Buildings](https://www.designingbuildings.co.uk/wiki/Lifts_for_office_buildings)
- 电池和充电时间：[普渡 BellaBot Pro](https://academy.pudutech.com/en/docs/bei-la-Pro-jian-jie)
- 机器人种类多、台数多，可以换成 [Open-RMF](https://github.com/open-rmf/rmf_task)。它的文档里没有提到会考虑机器人占着电梯让人多等
- 机器人让人多等多少：[Smith，2018](https://liftescalatorlibrary.org/paper_indexing/papers/00000161.pdf) 在 25 层的酒店里仿真，假设机器人进出各 2.4 s。Gazebo 里量到的要慢得多，正着进去 12.5 s，出来 5.7 s
- 几台机器人怎么排着用电梯：[Chakravarty 等，2025](https://www.mdpi.com/2227-7390/13/18/3031)，假设一部电梯一次只坐一台，两台一起坐留作以后再做
