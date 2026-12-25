## traffic_world_launch.py
带单行道的厂房加差速小车，用来跑半结构化道路（沿车道行驶）。

### 运行

```bash
ros2 launch xju_simu traffic_world_launch.py
```

另开一个终端遥控小车：

```bash
ros2 run xju_simu teleop_key
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `x_pos` | `0.0` | 小车初始位置，单位 m |
| `y_pos` | `-1.0` | 同上 |
| `z_pos` | `0.07` | 轮子半径是 0.07 m，这个高度刚好着地 |
| `gui` | `true` | `false` 时不开 Gazebo 界面 |

话题和常见问题见 [gz_world_launch.md](gz_world_launch.md)。

### 和其他功能包配合

```bash
ros2 launch xju_pnc nav2_task_launch.py map:=traffic.yaml
# 加载车道，之后发到 /traffic_goal 的目标都沿车道走
ros2 service call /xju_task xju_interfaces/srv/XjuTask "{type: 2, map: traffic}"
```

这张地图录制时的原点和场景原点差 0.6 m，小车的初始位置在地图里是 (0.6, -1.0)，而 AMCL 默认从 (0, 0) 开始，所以导航前要先给一次初始位姿。在 RViz 里点 2D Pose Estimate，或者：

```bash
ros2 topic pub --once /initialpose_ori geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 0.6, y: -1.0}, orientation: {w: 1.0}}}}"
```

车道的画法和加载见 [任务状态机](../../xju_pnc/doc/state_machine_node.md)。

### 对应原工程
`simu/launch/traffic_world.launch`、`simu/worlds/traffic.world`
