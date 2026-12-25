## nav2_ackermann_launch.py
阿克曼小车的导航：全局规划用状态格子，局部控制用 MPPI 的阿克曼模型，都不会要求原地转弯。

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

车型参数在 `config/ackermann.yaml`：最小转弯半径 0.45 m，可以倒车（-0.3 m/s），车体轮廓是以后轴为原点的矩形。

### 指令的去向
`/cmd_vel` 先由 [twist_to_ackermann](../../xju_simu/doc/twist_to_ackermann.md) 换算成前轮转角，再由 [servo_commands](../../xju_simu/doc/servo_commands.md) 分给各个轮子。

### 注意
- 掉头需要空间，终点贴着墙而且朝向相反时可能规划失败
- 录好的路径里有原地转弯时，阿克曼小车跟不了

### 对应原工程
`pnc/launch/mbf_ackermann.launch`、`pnc/param/teb_ackermann.yaml`
