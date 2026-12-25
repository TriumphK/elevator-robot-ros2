## perception_launch.py
启动感知节点和 RViz。

### 运行

```bash
# 终端 1
ros2 launch xju_simu bigscene_launch.py
# 终端 2，放几个会动的障碍物
ros2 launch xju_pnc dynamic_objects_launch.py
# 终端 3
ros2 launch xju_perception perception_launch.py
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `points_topic` | `vlp_points` | 三维激光点云的话题 |
| `params_file` | `config/perception.yaml` | 参数文件，每一项见 [perception_node](perception_node.md) |
| `rviz` | `true` | 是否打开 RViz |

### 正常现象
RViz 里地面和障碍物是两种颜色，每个障碍物外面有一个框。红色箭头是运动方向，固定 2 m 长，旁边的文字是编号和速度（m/s）。

### 对应原工程
原来没有 launch，直接 `rosrun xju_perception xju_perception`
