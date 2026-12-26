## nav2_ackermann_launch.py
阿克曼小车的导航：全局规划用状态格子，路径里已经考虑了转弯半径和倒车；局部控制用纯跟踪，照着路径走，不会要求原地转弯。

### 运行

```bash
# 终端 1，遥控窗口关掉
ros2 launch xju_simu ackermann_launch.py teleop:=false
# 终端 2
ros2 launch xju_pnc nav2_ackermann_launch.py
```

在 RViz 里点 2D Goal Pose 发目标，任务服务的用法和 [nav2_task_launch.py](nav2_task_launch.md) 一样。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `map` | `simple.yaml` | 二维地图 |
| `rviz` | `true` | 是否打开 RViz |

车体轮廓（以后轴为原点的矩形）和跟线参数在 `config/ackermann.yaml`，规划器和控制器的参数在 `config/planner_lattice.yaml`。可以倒车，最快 0.3 m/s。规划用的转弯半径由运动基元决定，最小 0.79 m，比车能做到的 0.45 m 大一些，留出跟踪的余量。

### 正常现象
- 需要掉头时会前后倒几把，像停车一样，每把 0.4 到 0.9 m
- 出发时规划一次，路上只在目标变了或者路径被挡住时才重新规划
- 偶尔到了终点朝向还差得多，就停 5 s 左右，后退 0.7 m，再重新规划着开进去

### 指令的去向
`/cmd_vel` 先由 [twist_to_ackermann](../../xju_simu/doc/twist_to_ackermann.md) 换算成前轮转角，再由 [servo_commands](../../xju_simu/doc/servo_commands.md) 分给各个轮子。

### 注意
- 掉头需要空间，终点贴着墙而且朝向相反时可能规划失败
- 遇到突然出现的障碍会停下来，路径被挡住就换一条，不会像差速小车那样贴着障碍绕
- 录好的路径里有原地转弯时，阿克曼小车跟不了

### 对应原工程
`pnc/launch/mbf_ackermann.launch`、`pnc/param/teb_ackermann.yaml`
