## amcl3d_launch.py
只启动三维粒子滤波定位 AMCL3D。`localization_3d_launch.py` 已经包含它。节点本身的说明见 [amcl3d_node](../../amcl3d/doc/amcl3d_node.md)。

### 运行前
有 16 线点云 `/vlp_points` 和里程计 `/odom_transform`（仿真里由 `xju_bridge_node` 发布）。

### 运行

```bash
ros2 launch xju_slam amcl3d_launch.py
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `map3d` | `simple.bt` | 八叉树地图，`xju_slam/map` 目录下的文件名，或者完整路径 |
| `amcl3d_params_file` | `config/amcl3d.yaml` | 参数文件，数值沿用原来的 launch |

### 话题重映射

| 节点里的名字 | 实际话题 |
| --- | --- |
| `laser_sensor` | `/vlp_points` |
| `odometry` | `/odom_transform` |
| `radiorange_sensor` | `/nanotron_node/range`，没有测距设备时不用管 |

### 正常现象
第一次用一张新地图时要先计算概率栅格，`simple.bt` 大概 40 s，大地图要几分钟，这期间没有 `map -> odom`。结果存在地图旁边（同名的 `.grid` 文件，`simple` 是 120 MB），下次直接读取。

### 对应原工程
`slam/launch/amcl3d.launch`
