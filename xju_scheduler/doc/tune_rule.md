## tune_rule
在快速仿真里调规则的 7 个数。不用 ROS，也不用 Gazebo。

### 运行

```bash
ros2 run xju_scheduler tune_rule          # 每轮 400 天，60 轮，两个核大约 10 min
ros2 run xju_scheduler tune_rule 600 90   # 每轮多跑一些天，多调几轮
```

最后把调好的数打印出来，填进 [rule_policy.hpp](../include/xju_scheduler/rule_policy.hpp) 的 `RuleParams`，重新编译。

### 什么时候要重新调
改了 [fleet_params.hpp](../include/xju_scheduler/fleet_params.hpp) 里扣分的办法，或者电梯、电池和仿真里差很多的时候。只是换了楼、换了机器人台数，不用调，现在的数是在 1 到 4 台、50 到 400 人的楼里调出来的，在 1 到 8 台的楼里重新调过一遍，只少扣 1%，就没有改。

### 7 个数管什么
每件任务打一个分，挑分最高的做：

`分 = 缓急的权重 / 要花的时间 * exp(-余量 / slack_scale - ride_cost * (坐几趟电梯 + 等几分钟电梯))`

| 名字 | 现在的值 | 管什么 | 去掉它，平均扣的分多多少 |
| --- | --- | --- | --- |
| `slack_scale` | 3200 s | 离最晚的时间越近越先做 | 22% |
| `ride_cost` | 0.5 | 少坐电梯，挑顺路的 | 31% |
| `hold_flexible` | 14.5 s | 等电梯要这么久以上，不急的先放一放 | 13% |
| `idle` | 95% | 没有活、电量低于它就去充电 | 14%（改成 60%） |
| `leave` | 95% | 充到这么多才出来做不着急的 | 5%（改成 50%） |
| `margin_normal`、`margin_flexible` | 700 s、800 s | 余量不到这么多，就算快来不及，不再放着 | 6%（改成 0） |

办法是 CMA-ES：每轮在现在的数附近随机试 14 组，往好的 7 组靠。
