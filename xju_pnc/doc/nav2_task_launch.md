## nav2_task_launch.py
点到点导航 + 任务状态机 + 禁行区 + 覆盖规划，是差速小车功能最全的一个启动文件。

### 运行

```bash
# 终端 1
ros2 launch xju_simu simple_world_launch.py
# 终端 2
ros2 launch xju_pnc nav2_task_launch.py
```

三维定位、换地图：

```bash
ros2 launch xju_pnc nav2_task_launch.py localization:=3d
ros2 launch xju_pnc nav2_task_launch.py map:=complex.yaml
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `localization` | `2d` | `2d` 用 AMCL；`3d` 用 AMCL3D；`none` 表示定位已经在别处启动 |
| `map` | `simple.yaml` | 二维地图，`localization:=2d` 时有效。3D 定位固定用 `3dsimple.yaml` 和 `simple.bt` |
| `rviz` | `true` | 是否打开 RViz |

### 能做什么

| 功能 | 怎么用 |
| --- | --- |
| 点到点导航 | RViz 里点 2D Goal Pose。这个配置里它发到 `/traffic_goal`，没有加载车道时状态机会原样转给 Nav2 |
| 录路径、走路径 | `/xju_task` 服务，见 [state_machine_node](state_machine_node.md) |
| 覆盖一块区域 | 同上，录制后选弓字形或回字形 |
| 沿车道行驶 | 同上，先加载车道再发目标 |
| 二维码停靠 | 同上，另外要启动 [xju_bundle_launch.py](../../xju_perception/doc/xju_bundle_launch.md) |
| 禁行区、虚拟墙 | `/xju_zone` 服务，见 [keep_out_layer](../../xju_costmap_plugins/doc/keep_out_layer.md) |

### 快速试一遍

```bash
# 走一条录好的路径，共 4 段，约 39 m
ros2 service call /xju_task xju_interfaces/srv/XjuTask "{type: 0, command: 0, path_name: path_20221111_220337}"
# 看状态
ros2 topic echo /xju_task_status
# 中途停止
ros2 service call /xju_task xju_interfaces/srv/XjuTask "{type: 0, command: 2}"
```

### 对应原工程
`pnc/launch/move_base_flex.launch`
