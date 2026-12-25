## mapping_launch.py
用 slam_toolbox 建二维栅格地图，代替原来的 gmapping。

### 运行前
仿真已经启动，或者真车上有 `/scan` 和 `odom -> base_link` 的 TF。

### 运行

```bash
# 终端 1
ros2 launch xju_simu simple_world_launch.py
# 终端 2
ros2 launch xju_slam mapping_launch.py
# 终端 3，开着小车把各个角落走一遍
ros2 run xju_simu teleop_key
```

走完以后保存地图：

```bash
ros2 run nav2_map_server map_saver_cli -f ~/my_map --ros-args -p save_map_timeout:=10.0
```

会得到 `my_map.pgm` 和 `my_map.yaml`。`save_map_timeout` 是等地图的时间，默认只有 2 s，电脑慢的时候不够，会提示 `Failed to spin map subscription`。定位、导航时用 `map:=$HOME/my_map.yaml` 指定，或者放进 `xju_slam/map` 后重新编译，直接写文件名。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `rviz` | `true` | 是否打开 RViz |
| `params_file` | `config/mapping.yaml` | slam_toolbox 的参数文件 |

`config/mapping.yaml` 里常调的几项：

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `resolution` | `0.05` | 地图分辨率，m |
| `minimum_travel_distance` | `0.5` | 走多远加入一帧，m。原来 gmapping 是 1.0，走密一点回环更稳 |
| `minimum_travel_heading` | `0.5` | 转多少加入一帧，rad |
| `do_loop_closing` | `true` | 回环检测 |

### 话题
- 订阅 `/scan`、`/tf`
- 发布 `/map`、`map -> odom` 的 TF

### 常见问题
- **RViz 里没有地图**：小车还没动，走几步就有了
- **提示 `Message Filter dropping message`**：时间不一致，检查所有节点的 `use_sim_time` 是不是相同
- 想边走边自动探索，用 [explore_launch.py](../../xju_explore/doc/explore_launch.md)

### 对应原工程
`slam/launch/mapping.launch`
