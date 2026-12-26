## nav2_lattice_launch.py
和 [nav2_task_launch.py](nav2_task_launch.md) 一样，只是点到点导航换成状态格子规划器（Smac Lattice）。规划出来的路径由一组运动基元拼成，每一段都满足最小转弯半径，不会出现急转弯，需要时会倒车。控制器用纯跟踪，照着路径走。

### 运行

```bash
# 终端 1
ros2 launch xju_simu simple_world_launch.py
# 终端 2
ros2 launch xju_pnc nav2_lattice_launch.py
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `localization` | `2d` | `2d` / `3d` / `none` |
| `map` | `simple.yaml` | 二维地图 |
| `rviz` | `true` | 是否打开 RViz |

规划器和控制器的参数在 `config/planner_lattice.yaml`，规划器常调的有：

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `reverse_penalty` | `5.0` | 越大越不愿意倒车 |
| `non_straight_penalty` | `2.0` | 越大越喜欢走直线 |
| `cost_penalty` | `2.0` | 越大离障碍物越远 |
| `max_planning_time` | `5.0` | 规划超时，s |

### 正常现象
- 出发时规划一次，路上只在目标变了或者路径被挡住时才重新规划
- 终点朝向和来的方向不一致时，会前后倒几把摆正；偶尔到了终点朝向还差得多，就停 5 s 左右，后退 0.7 m，再重新规划着开进去

### 注意
- 规划出来的朝向只有 16 个，到点后的朝向和给的目标最多会差二十几度。要停得准，用 [nav2_task_launch.py](nav2_task_launch.md)
- 终点的朝向会影响路径，目标朝向给反时小车会绕一圈或者倒进去
- 第一次启动要计算查找表，比 `nav2_task_launch.py` 慢几秒
- 运动基元怎么来的、怎么换成自己的，见 [mprim_to_lattice.py](mprim_to_lattice.md)

### 对应原工程
`pnc/launch/mbf_sbpl.launch`
