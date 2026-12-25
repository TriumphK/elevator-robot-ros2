## rotate_map
找到地图里最长的一面墙，把地图转到墙是水平的。`carto_launch.py` 已经启动它。

### 运行

```bash
ros2 run xju_slam rotate_map --ros-args -p use_sim_time:=true
```

### 话题

| 话题 | 类型 | 方向 |
| --- | --- | --- |
| `/carto_map` | `nav_msgs/OccupancyGrid` | 订阅，原始地图 |
| `/map` | `nav_msgs/OccupancyGrid` | 发布，摆正后的地图，最多 5 s 更新一次 |
| `/current_longest` | `visualization_msgs/Marker` | 发布，找到的最长的墙，RViz 里显示成蓝色箭头 |
| `map -> carto_map` | TF | 发布，50 Hz |

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `min_line_length` | `30.0` | 短于这么多格的线不算墙。`carto_launch.py` 的地图分辨率是 0.1 m，即 3 m |
| `map_frame` | `map` | 摆正后的坐标系 |
| `carto_frame` | `carto_map` | 原始地图的坐标系 |

### 什么时候会改变方向
- 第一次找到够长的墙
- 之后出现明显更长（超过 10%）的墙
- 方向基本不变（1° 到 10°）时做微调

两面差不多长的墙互相垂直时不会来回切换。

### 对应原工程
`slam/node/rotate_map.cpp`。原来输出的地图上下颠倒，遇到两面差不多长的墙时方向会来回跳，现在都改掉了。
