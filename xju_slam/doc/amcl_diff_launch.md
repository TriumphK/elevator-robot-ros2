## amcl_diff_launch.py
只启动 AMCL。`localization_launch.py` 已经包含它，单独运行一般是为了换参数文件。

### 运行前
已经有 `/map`、`/scan` 和 `odom -> base_link` 的 TF。

### 运行

```bash
ros2 launch xju_slam amcl_diff_launch.py
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `amcl_params_file` | `config/amcl.yaml` | AMCL 参数文件 |

`config/amcl.yaml` 由原来的 `amcl_diff.launch` 换算，名字按 `nav2_amcl` 改写，例如 `odom_alpha1` 变成 `alpha1`，`laser_z_hit` 变成 `z_hit`。下面几项调过：

| 参数 | 现在 | 原来 | 说明 |
| --- | --- | --- | --- |
| `alpha1` 到 `alpha4` | `0.05` | `0.2`、`0.2`、`0.8`、`0.2` | 里程计噪声。越大粒子散得越开 |
| `max_beams` | `60` | `30` | 每帧用多少条激光 |
| `min_particles`、`max_particles` | `500`、`2000` | `100`、`1000` | 粒子数 |

在 `traffic` 地图里绕一圈 107 m 对比：原来的数值平均误差 0.45 m、最大 1.66 m，主要是沿走廊方向的偏差；现在平均 0.08 m、最大 0.23 m。真车的里程计打滑厉害时，把 `alpha3`、`alpha4` 往大调。

### 话题

| 话题 | 方向 | 说明 |
| --- | --- | --- |
| `/scan`、`/map` | 订阅 | |
| `/initialpose` | 订阅 | 初始位姿 |
| `/amcl_pose` | 发布 | 定位结果 |
| `/particle_cloud` | 发布 | 粒子，RViz 里用 `nav2_rviz_plugins/ParticleCloud` 显示 |
| `map -> odom` | 发布 TF | |

### 常见问题
- **没有 `map -> odom`**：AMCL 要收到地图和激光，并且有初始位姿才开始发。参数里已经设置从 (0, 0) 开始
- **小车不动时粒子不收敛**：正常，走动 0.2 m 或转动 0.5 rad 才更新一次

### 对应原工程
`slam/launch/amcl_diff.launch`
