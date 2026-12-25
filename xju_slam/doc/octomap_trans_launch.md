## octomap_trans_launch.py
把三维点云地图转成八叉树，再投影成二维栅格地图，给导航用。

### 运行

```bash
# 终端 1，提供三维点云地图。这里用 AMCL3D 发布的地图点云
ros2 launch xju_slam localization_3d_launch.py
# 终端 2
ros2 launch xju_slam octomap_trans_launch.py
```

用别的点云地图，例如 LIO-SAM 刚建好的：

```bash
ros2 launch xju_slam octomap_trans_launch.py cloud_topic:=/lio_sam/mapping/map_global
```

保存结果：

```bash
# 二维地图
ros2 run nav2_map_server map_saver_cli -f ~/3dmap -t /projected_map --ros-args -p save_map_timeout:=10.0
# 八叉树
ros2 run octomap_server octomap_saver_node --ros-args -p octomap_path:=$HOME/map.bt
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `cloud_topic` | `/amcl3d_node/map_point_cloud` | 三维地图点云 |

写在 launch 里的几个固定值：分辨率 0.05 m，只取地图坐标系里高 0.1 m 到 0.7 m 的点。高度范围要按自己地图的原点改，太低会把地面当成障碍。

### 话题
- 订阅 `cloud_topic`
- 发布 `/projected_map`（二维地图）、`/octomap_binary`、`/octomap_full`

### 对应原工程
`slam/launch/octomap_trans.launch`
