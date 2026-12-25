## localization_launch.py
二维定位：静态地图 + 重定位 + AMCL。只想看定位、不需要导航时用它；导航的 launch 已经包含它。

### 运行

```bash
# 终端 1
ros2 launch xju_simu simple_world_launch.py
# 终端 2
ros2 launch xju_slam localization_launch.py
# 终端 3，开着小车看粒子收敛
ros2 run xju_simu teleop_key
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `map` | `simple.yaml` | `xju_slam/map` 目录下的文件名，或者完整路径 |
| `rviz` | `true` | 是否打开 RViz |

### 启动的节点

| 节点 | 作用 |
| --- | --- |
| `map_server` | 见 [map_server_launch.py](map_server_launch.md) |
| `xju_relocation` | 见 [xju_relocation](xju_relocation.md) |
| `amcl` | 见 [amcl_diff_launch.py](amcl_diff_launch.md) |

### 正常现象
- 小车从原点出发时，激光和墙一开始就重合
- 位置不对时，在 RViz 里点 2D Pose Estimate，在小车的大概位置按住鼠标、朝车头方向拖一下，激光会自动对齐到墙上。给的位置差 1 m、角度差 30° 以内都可以

### 对应原工程
`slam/launch/localization.launch`
