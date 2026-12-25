## carto_launch.py
用 Cartographer 建二维地图，并把地图转到最长的墙是水平的。Cartographer 的地图方向取决于起步时车头的朝向，不摆正的话房间是斜的。

### 运行

```bash
# 终端 1
ros2 launch xju_simu simple_world_launch.py
# 终端 2
ros2 launch xju_slam carto_launch.py
# 终端 3
ros2 run xju_simu teleop_key
```

保存摆正后的地图：

```bash
ros2 run nav2_map_server map_saver_cli -f ~/carto_map
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `rviz` | `true` | 是否打开 RViz |

Cartographer 自己的参数在 `config/xju_carto_2d.lua`。

### 坐标系和话题

```
map ──(rotate_map)──> carto_map ──(cartographer)──> odom ──> base_link
```

| 话题 | 说明 |
| --- | --- |
| `/carto_map` | Cartographer 的原始地图，分辨率 0.1 m |
| `/map` | 摆正后的地图，每 5 s 更新一次，见 [rotate_map](rotate_map.md) |

### 正常现象
RViz 里同时显示两张地图，走出一段较长的墙以后，`/map` 里的墙变成水平的，终端提示 `Longest line ... rotate map to ...`。

### 常见问题
- **`/map` 一直没有**：要等收到第一张 `/carto_map` 以后最多 5 s
- **保存地图时提示 `Failed to spin map subscription`**：默认只等 2 s，电脑慢的时候不够，命令最后加上 `--ros-args -p save_map_timeout:=10.0`
- **换成自己的车**：`lua` 里的 `tracking_frame`、`published_frame` 要改成自己的坐标系；没有里程计时把 `use_odometry` 改成 `false`

### 对应原工程
`slam/launch/carto.launch`
