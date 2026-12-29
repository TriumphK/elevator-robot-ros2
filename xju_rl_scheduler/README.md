## xju_rl_scheduler
强化学习调度：给一台到四台机器人派活、安排充电，每次做什么由一个训练好的小网络选。

它是单独的一种算法，和 [xju_scheduler](../xju_scheduler/README.md) 的规则法互不影响。两个包提供一样的服务和话题，**二选一，不要同时启动**。现在是 v1 版。

### 和规则法的区别

| | 规则法 `xju_scheduler` | 强化学习 `xju_rl_scheduler` |
| --- | --- | --- |
| 怎么选 | 每件任务套公式打分，没有活就去充电 | 每一种安排都由网络打分：做某件任务、去充电、先等着，选最高的 |
| 考虑多远 | 只看这一件任务 | 训练时算到以后 5 h 会扣多少分 |
| 参数 | 7 个，用 CMA-ES 调出来的 | 7617 个，用 PPO 训练出来的 |
| 机器人 | 最多 8 台 | 1 到 4 台，再多自动改用规则法 |
| 启动 | `scheduler_launch.py` | `rl_scheduler_launch.py` |
| 节点 | `task_scheduler_node` | `rl_scheduler_node` |
| 派得不对时 | 看公式就知道为什么 | 说不清为什么，只能回到仿真里比 |

收任务、盯着机器人做完、电量底线、出了问题怎么办、快速仿真，两种算法用的是同一份代码，在 `xju_scheduler` 里。机器人和充电桩的配置也是同一份，换算法不用改。

### 快速开始

```bash
# 不用 Gazebo：强化学习给三台虚拟的机器人派活，工作一天，十几分钟跑完
ros2 launch xju_rl_scheduler rl_fleet_sim_launch.py
# 同一天换成规则法，比一比最后打印的结果
ros2 launch xju_scheduler fleet_sim_launch.py
```

在 Gazebo 里让一台机器人干活，前两个终端和规则法一样，第三个换成：

```bash
ros2 launch xju_rl_scheduler rl_scheduler_launch.py sim_battery:=true battery_faster:=20.0
```

### 文件

| 文件 | 作用 | 说明 |
| --- | --- | --- |
| `rl_scheduler_launch.py` | 启动调度，配合 `elevator_launch.py` 用 | [说明](doc/rl_scheduler_launch.md) |
| `rl_fleet_sim_launch.py` | 三台虚拟的机器人工作一天，不用 Gazebo | [说明](doc/rl_fleet_sim_launch.md) |
| `rl_scheduler_node` | 收任务、用网络派活、安排充电、报进度 | [说明](doc/rl_scheduler_node.md) |
| `train_rl` | 训练网络 | [说明](doc/train_rl.md) |
| `compare_policies` | 和规则法、常见派法、往前推演比较 | [说明](doc/compare_policies.md) |
| `config/rl_v1.txt` | 训练好的网络 | |
| `include/xju_rl_scheduler/rl_policy.hpp` | 网络，和它的输入怎么算 | |

### 算法

![强化学习调度算法：离线训练、网络结构、在线决策](../doc/images/rl_scheduler.png)

(a) 离线训练，程序是 `train_rl`；(b) 策略网络与价值网络；(c) 在线决策，节点是 `rl_scheduler_node`，算例由 v1 网络实际算出。橙色是本算法，蓝色在 `xju_scheduler` 里，与规则法共用。图的源文件是 [rl_scheduler.tex](../doc/images/rl_scheduler.tex)，用 XeLaTeX 编译。

**问题建模**

把派活和充电建模为半马尔可夫决策过程（SMDP）[1]。决策由事件触发：新任务到达、机器人空闲；空闲的机器人每 3 min、充电中的每 10 min 重新决策一次。因此相邻两次决策的间隔 $`\Delta t_k`$ 不等长。

| 符号 | 定义 |
| --- | --- |
| 状态 $`s_k`$ | 编码为 30 维向量 $`\mathbf{x}^{s}`$：时刻；现在和 15 min、30 min、1 h、2 h 后的候梯时间预测，当天的拥挤程度；本机的电量、位置；其他机器人的空闲、充电、电量和最早可用时间；空闲的充电桩数；三类任务的数量和最紧的剩余时间，已拖期、快到期的任务数，总工作量 |
| 动作 $`a_i`$ | 执行一件任务（超过 16 件时取期限最近的 16 件）、充电或等待，各编码为 22 维向量 $`\mathbf{x}^{a}_{i}`$：动作类型；到达取货点和完成的时间；乘梯次数、候梯时间；返桩电量；缓急、时限裕度；是否就在本层取货；其他机器人能否更早到达；目的楼层是否还有任务 |
| 可行动作集 $`\mathcal{A}(s_k)`$ | 满足电量约束的动作：执行 $`a_i`$ 并返回充电桩后，剩余电量 $`b_i`$ 不低于 15%。不满足的不参与评分，网络选不到 |
| 代价 $`c_k`$ | 到下一次决策为止新增的代价：任务拖期 $`T_i`$（min）、乘客因机器人产生的延误 $`W`$（人·min）、电费 $`E`$（元），[明细](doc/compare_policies.md#扣分) |

```math
c_k=\sum_i w_i\,\Delta T_i+\Delta W+\Delta E,\qquad
r_k=-\frac{\kappa\,c_k}{c_0+C_{\mathrm{rule}}(\xi)},\qquad
\gamma_k=\exp\left(-\frac{\Delta t_k}{\tau}\right)
```

奖励 $`r_k`$ 用规则法在同一场景 $`\xi`$ 的总代价 $`C_{\mathrm{rule}}(\xi)`$ 归一化，忙的日子和闲的日子一样重要。折扣 $`\gamma_k`$ 按实际经过的时间算；充电的好处要几个小时以后才体现，所以 $`\tau`$ 取 5 h。

**网络**

```math
z_i=f_\theta(\mathbf{x}^{s},\mathbf{x}^{a}_{i}),\qquad
\pi_\theta(a_i\mid s)=\frac{\exp z_i}{\sum_{j}\exp z_j}
```

每个候选动作由同一个网络单独评分，参数共享，所以任务有多少件都能用。训练时按 $`\pi_\theta`$ 抽样，保证探索；在线时取评分最高的动作，每次约 20 μs。

**训练**

1. 场景随机化：每个场景 $`\xi`$ 是一天，机器人 1 到 4 台，楼内 50 到 400 人，任务量、时限、电池参数随机，偶尔有机器人故障、电梯停运
2. 预训练：模仿规则法 40 次迭代，得到 $`\theta`$ 的初值
3. 策略优化：PPO [2] 迭代 900 次，每次 160 天，约 7 万次决策。优势 $`\hat A_k`$ 用 GAE [3] 估计，$`V_\phi`$ 是价值网络

```math
\delta_k=r_k+\gamma_k V_\phi(s_{k+1})-V_\phi(s_k),\qquad
\hat A_k=\delta_k+\lambda\gamma_k\hat A_{k+1}
```

```math
\max_\theta\ \hat{\mathbb{E}}_k\left[\min\left\{\rho_k\hat A_k,\ \mathrm{clip}(\rho_k,1-\epsilon,1+\epsilon)\,\hat A_k\right\}+\beta\,\mathcal{H}_k\right],\qquad
\rho_k=\frac{\pi_\theta(a_k\mid s_k)}{\pi_{\theta_{\mathrm{old}}}(a_k\mid s_k)}
```

4. 模型选择：参数滑动平均为 $`\bar\theta`$，每 25 次迭代在 1000 个没练过的场景上验证，保留代价最低的一组

| 参数 | 取值 |
| --- | --- |
| 拖期权重 $`w_i`$，急件 / 普通 / 不急的 | 3 / 1 / 0.5 |
| 奖励的缩放 $`\kappa`$、$`c_0`$ | 20、60 |
| 折扣的时间常数 $`\tau`$ | 5 h |
| GAE 的 $`\lambda`$ | 0.95 |
| PPO 的截断 $`\epsilon`$ | 0.2 |
| 熵系数 $`\beta`$ | 0.01，线性减到 0 |
| 学习率（Adam） | 策略网络 6e-4，线性减到 6e-5；价值网络是它的 3 倍 |
| 小批量，每次迭代重复几遍 | 2048，4 遍 |
| 参数滑动平均 $`\alpha`$ | 0.1 |
| 网络 | 两层各 64 个，tanh；策略网络共 7617 个参数 |

### 效果
在快速仿真里，每种情况跑 1000 天，调参和训练时都没有用过这些日子。数是平均一天扣的分，越少越好。

| 机器人，每天多少件任务 | 常见派法 | 规则法 | 强化学习 | 比规则法 |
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

不好的地方：
- 普通任务准时的从 99.8% 降到 99.5%
- 一台机器人每天 75 件、怎么派都忙不过来时，没有好处
- 没有活的时候，让机器人停在最后干活的地方等，电量低了才回充电桩，要看会不会挡路

换了训练时没有的情况，比如坏一台机器人、电梯停半小时、八层楼、500 人，也比规则法少扣 14% 到 23%，见[验证情况](../doc/verification.md#派活和充电)。

### 什么时候用它
真的楼里还没有试过，建议先用规则法。同时记下每趟等电梯多久、每件任务用多久、耗多少电，攒几周以后用这些数据改仿真、重新训练，再换成它比一比。

### 版本

| 版本 | 日期 | 网络 | 练了多少 | 比规则法 |
| --- | --- | --- | --- | --- |
| v1 | 2026-12-29 | `rl_v1.txt` | 900 轮，6086 万次决定，1 到 4 台机器人 | 少扣 11% 到 27% |

以后重新训练的叫 `rl_v2.txt`，旧的留着，启动时用 `policy_file:=rl_v1.txt` 选。

### 参考
1. 半马尔可夫决策过程的强化学习：[Bradtke、Duff，NIPS 1994](https://proceedings.neurips.cc/paper/1994/hash/07871915a8107172b3b5dc15a6574ad3-Abstract.html)
2. PPO：[Schulman 等，2017](https://arxiv.org/abs/1707.06347)
3. GAE：[Schulman 等，ICLR 2016](https://arxiv.org/abs/1506.02438)

相近的研究：
- 用 PPO 决定仓库机器人什么时候充电：[Bischoff 等，2025](https://arxiv.org/abs/2505.11136)、[Shaji 等，2026](https://arxiv.org/abs/2607.05683)。这里也用 PPO，另外加了先照规则法学、写死电量底线两条，练得更稳
- 给电梯选派法时，楼小、电梯少，强化学习没有好处：[KTH 学位论文，2015](https://www.kth.se/social/files/588617c2f276547fe1dbf8d2/AJanssonKUgglaLingvall_dkand15.pdf)。所以一定要和调好的规则比，不能只和常见派法比
