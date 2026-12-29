## battery_sim_node
仿真里的电池，发布 `/battery_state`。真的机器人不用它。

### 运行
`xju_scheduler` 的 [scheduler_launch.py](../../xju_scheduler/doc/scheduler_launch.md)、`xju_rl_scheduler` 的 [rl_scheduler_launch.py](../../xju_rl_scheduler/doc/rl_scheduler_launch.md) 加上 `sim_battery:=true` 就会启动它。单独运行：

```bash
ros2 run xju_simu battery_sim_node --ros-args -p use_sim_time:=true -p faster:=20.0
```

### 做什么
- 走路时耗电多，停着、坐电梯时少
- 停在充电桩 0.5 m 以内就充电，80% 以上越充越慢
- 在哪一层看 `/elevator/floor_state`，在什么位置看 TF 里 `map` 到 `base_link`

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `faster` | 1.0 | 耗电和充电比真的快多少倍，不用等几个小时 |
| `start_level` | 1.0 | 一开始的电量，0 到 1 |
| `battery.capacity` | 660.0 | 容量 Wh |
| `battery.moving_power`、`battery.standing_power` | 130.0、65.0 | 走路、停着时的功率 W |
| `battery.charge_power`、`battery.full_power` | 180.0、35.0 | 80% 以下、快充满时的充电功率 W |
| `charger_floor`、`charger_poses` | `F1`、`[0.0, 0.0, 0.0]` | 充电桩在哪一层、什么位置 |
| `charger_range` | 0.5 | 离充电桩多近算停上了 m |

### 话题
- 订阅 `/odom`、`/elevator/floor_state`
- 发布 `/battery_state`，每秒一次
