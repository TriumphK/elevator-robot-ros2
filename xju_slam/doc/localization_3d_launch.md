## localization_3d_launch.py
三维定位：二维投影地图 + 重定位 + AMCL3D。二维地图给导航用，八叉树地图给定位用。

### 运行

```bash
# 终端 1
ros2 launch xju_simu simple_world_launch.py
# 终端 2
ros2 launch xju_slam localization_3d_launch.py
# 终端 3
ros2 run xju_simu teleop_key
```

要接着做导航，直接用：

```bash
ros2 launch xju_pnc nav2_task_launch.py localization:=3d
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `map2d` | `3dsimple.yaml` | 二维地图，`xju_slam/map` 目录下的文件名，或者完整路径 |
| `map3d` | `simple.bt` | 八叉树地图，同上 |
| `rviz` | `true` | 是否打开 RViz |

### 换成大场景

```bash
# 终端 1
ros2 launch xju_simu bigscene_launch.py
# 终端 2，只启动定位
ros2 launch xju_slam localization_3d_launch.py map2d:=3dcomplex.yaml map3d:=complex.bt
# 终端 3，给初始位姿
ros2 topic pub --once /initialpose_ori geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: -0.25, y: 0.1}, orientation: {z: 0.0532, w: 0.9986}}}}"
```

这张地图录制时的方向和场景差 6.1°，小车从默认位置出生时在地图里的位姿是 (-0.25, 0.10, 6.1°)，所以要先给一次初始位姿。也可以在 RViz 里点 2D Pose Estimate。要接着导航，再开一个终端运行 `ros2 launch xju_pnc nav2_task_launch.py localization:=none rviz:=false`。

### 启动的节点

| 节点 | 作用 |
| --- | --- |
| `map_server` | 见 [map_server_launch.py](map_server_launch.md) |
| `xju_relocation` | 见 [xju_relocation](xju_relocation.md)。它要用 `/scan`，三轮车没有二维激光，会把你给的位姿原样转发 |
| `amcl3d_node` | 见 [amcl3d_launch.py](amcl3d_launch.md) |

### 正常现象
RViz 里当前帧点云和三维地图重合，粒子聚成一小团跟着车走。

### 常见问题
- **终端提示 `AMCL jump detected`**：粒子跑飞了，之后只靠里程计推算，在 RViz 里点 2D Pose Estimate 重新给位姿就能恢复

### 对应原工程
`slam/launch/3dlocalization.launch`
