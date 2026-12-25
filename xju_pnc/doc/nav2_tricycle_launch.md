## nav2_tricycle_launch.py
三轮车的导航。车上只有 16 线激光，所以用三维定位，其他和阿克曼小车相同。

### 运行

```bash
# 终端 1，遥控窗口关掉
ros2 launch xju_simu tricycle_launch.py teleop:=false
# 终端 2
ros2 launch xju_pnc nav2_tricycle_launch.py
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `rviz` | `true` | 是否打开 RViz |

地图固定是 `3dsimple.yaml`（导航）和 `simple.bt`（定位）。换地图时用 [navigation_launch.py](navigation_launch.md) 的 `localization:=none`，另外单独启动 [localization_3d_launch.py](../../xju_slam/doc/localization_3d_launch.md)。

### 正常现象
RViz 里当前点云和三维地图重合。没重合时点 2D Pose Estimate 给一个比较准的位姿：三轮车没有二维激光，重定位不会帮你匹配。

### 对应原工程
`pnc/launch/mbf_tricycle.launch`
