## xju_scheduler
调度功能包：给一台或者几台机器人派活、安排充电。它决定哪台做哪件、先做哪件、什么时候去充电；怎么走、怎么坐电梯，还是每台机器人自己的 [xju_elevator](../xju_elevator/README.md) 负责。

派活有两种办法，用参数 `policy` 换：`rule` 是调好的规则，默认用它；`net` 是用强化学习训练出来的小网络。

### 快速开始

```bash
# 不用 Gazebo：三台虚拟的机器人在五层楼里工作一天，十几分钟跑完
ros2 launch xju_scheduler fleet_sim_launch.py policy:=net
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
| `task_scheduler_node` | 收任务、派活、安排充电、报进度 | [说明](doc/task_scheduler_node.md) |
| `fleet_sim_node` | 虚拟的机器人、电梯和坐电梯的人 | [说明](doc/fleet_sim_node.md) |
| `scheduler_trial.py` | 在 Gazebo 里自动测试 | [说明](doc/scheduler_trial.md) |
| `train_policy` | 用强化学习训练派活的网络 | [说明](doc/train_policy.md) |
| `tune_rule` | 调规则法的几个数 | [说明](doc/tune_rule.md) |
| `compare_policies` | 比较几种派活的办法 | [说明](doc/compare_policies.md) |

### 每次怎么决定
1. 有机器人空出来，或者来了新任务，就问一次：这台机器人现在做什么
2. 先列出能选的：做某一件任务、去充电、先等着。做完以后电量回不到充电桩的，不列出来，所以不管哪种办法都不会没电停在半路
3. `rule` 给每件任务打分：急的、快来不及的、不用多坐电梯的分高；没有活就去充电
4. `net` 也是给每一种安排打分，只是分数由网络算。它看得到每台机器人在哪、多少电、什么时候空出来，每件任务从哪到哪、还剩多少时间，电梯平时这个时候挤不挤、今天挤不挤

### 哪种办法好
在快速仿真里，每种情况跑 1000 天，调参和训练时都没有用过这些日子。数是平均一天扣的分，越少越好：任务晚了、机器人占电梯让人多等、电费都要扣分，[怎么算](doc/compare_policies.md#扣分)。

| 机器人，每天多少件任务 | 常见派法 | 规则法 `rule` | 强化学习 `net` | 强化学习比规则法 |
| --- | --- | --- | --- | --- |
| 1 台，30 件 | 66 | 57 | 48 | −15% |
| 1 台，50 件 | 134 | 107 | 92 | −14% |
| 2 台，80 件 | 148 | 117 | 94 | −20% |
| 2 台，120 件 | 348 | 188 | 156 | −17% |
| 3 台，120 件 | 242 | 183 | 133 | −27% |
| 3 台，180 件 | 540 | 283 | 216 | −24% |
| 3 台，230 件，快忙不过来了 | 4010 | 533 | 474 | −11% |
| 4 台，240 件 | 960 | 400 | 292 | −27% |

常见派法是急件先做、其余先来先做、派给最近的空闲机器人、电量低于 30% 才去充电。

![三种派法每天坐几趟电梯](../doc/images/scheduler.png)

三台机器人、每天 180 件时，强化学习好在三个地方：
- **少空跑**：送货要坐的电梯三种派法都是 127 趟，它把空跑（去接下一件、去充电）从 116 趟减到 82 趟
- **避开人多的时候**：上班、午饭、下班这三段一共从 80 趟减到 62 趟。人因为机器人多花的时间少 22%，急件准时的从 93% 到 96%
- **不急着充电**：白天慢慢用到四成，留到晚上再充。规则法一有空就去充

代价是普通任务准时的从 99.8% 降到 99.5%。一台机器人每天 75 件、怎么派都忙不过来时，它没有好处。换了训练时没有的情况，比如坏一台机器人、电梯停半小时、八层楼、500 人，也比规则法少扣 14% 到 23%，见[验证情况](../doc/verification.md#派活和充电)。

默认仍然用 `rule`：真的楼里还没有试过，规则派错了容易看出原因。想试强化学习就加 `policy:=net`，随时可以换回来。

### 还没有做的
- 这些数都来自快速仿真。电梯的用时是在 Gazebo 里量的，人坐电梯的规律来自公开的调查；任务多少、机器人耗电是估的。真的楼里会差多少，要接上以后记几周数据才知道
- 几台机器人一起，只在快速仿真和虚拟机器人里跑过；Gazebo 里只有一台
- 机器人在走廊里互相让路不归它管
- 省电费不是重点：一台机器人充满一次不到 1 度电，三台一天的电费一两元

### 参考
- 用 PPO 决定仓库机器人什么时候充电：[Bischoff 等，2025](https://arxiv.org/abs/2505.11136)、[Shaji 等，2026](https://arxiv.org/abs/2607.05683)。这里也用 PPO，另外加了先照规则法学、写死电量底线两条，练得更稳
- 给电梯选派法时，楼小、电梯少，强化学习没有好处：[KTH 学位论文，2015](https://www.kth.se/social/files/588617c2f276547fe1dbf8d2/AJanssonKUgglaLingvall_dkand15.pdf)。所以一定要和调好的规则比，不能只和常见派法比
- 办公楼什么时候坐电梯的人多：[Designing Buildings](https://www.designingbuildings.co.uk/wiki/Lifts_for_office_buildings)
- 电池和充电时间：[普渡 BellaBot Pro](https://academy.pudutech.com/en/docs/bei-la-Pro-jian-jie)
- 机器人种类多、台数多，可以换成 [Open-RMF](https://github.com/open-rmf/rmf_task)。它的文档里没有提到会考虑机器人占着电梯让人多等
