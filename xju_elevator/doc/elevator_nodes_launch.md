## elevator_nodes_launch.py
只启动乘电梯的六个节点，不包括定位、导航和标签识别。已经有自己的 Nav2 时用它；一般直接用 [elevator_launch.py](elevator_launch.md)。

### 运行

```bash
ros2 launch xju_elevator elevator_nodes_launch.py
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `params_file` | `config/elevator.yaml` | 楼层和电梯的配置 |
| `voice` | `true` | 要不要出声 |
| `voice_file` | `config/elevator_voice.yaml` | 机器人说的每一句话 |
| `voice_dir` | 功能包里的 `voice` | 录音放在哪里 |
| `initial_floor` | `F1` | 启动时在哪一层 |

### 启动的节点

| 节点 | 作用 |
| --- | --- |
| [sensor_guard](sensor_guard_node.md) | 监视传感器，发布 `/scan` 和 `/cmd_vel` |
| [ride_detector](ride_detector_node.md) | 判断电梯在不在动 |
| [elevator_link](elevator_link_node.md) | 和电梯通信 |
| [floor_manager](floor_manager_node.md) | 判断楼层，换地图 |
| [elevator_coordinator](elevator_coordinator_node.md) | 乘梯流程，动作 `/go_to_floor` |
| [voice](voice_node.md) | 把机器人说的话念出来 |

### 对 Nav2 的要求
- 激光用 `/scan`，速度发到 `/cmd_vel_smoothed`。这两个都要经过 `sensor_guard`，否则传感器坏了时不会停车
- 地图由 `map_server` 发布，定位用 AMCL，能收 `/initialpose`
- 代价地图里三维激光的话题改成 `/obstacle_points`
- 到点精度 0.2 m、0.15 rad 左右。轿厢只有 1.6 m，停得太偏会挡住别人，或者掉不了头
- 转得快一些，0.8 rad/s 左右。进出电梯前后都要转身，太慢会一直占着电梯
- 控制器有两个：平时用的和在轿厢里用的，名字写在 `hall_controller`、`cabin_controller`，行为树按话题 `/controller_selector` 换。只有一个的话，两个参数写成一样

`config/elevator_nav.yaml` 就是照这些要求改的，可以参考。
