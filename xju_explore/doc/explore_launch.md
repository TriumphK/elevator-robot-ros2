## explore_launch.py
自主探索建图，一条命令启动全部需要的东西：Cartographer 建图 + Nav2 导航 + 探索节点 + RViz。

### 运行

```bash
# 终端 1
ros2 launch xju_simu simple_world_launch.py
# 终端 2
ros2 launch xju_explore explore_launch.py
```

启动后小车先原地转一圈，然后自己出发。没有新边界时回到出发点，终端提示 `Explore finished, total time is ... s.`，再保存地图：

```bash
ros2 run nav2_map_server map_saver_cli -f ~/explore_map --ros-args -p save_map_timeout:=10.0
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `rviz` | `true` | 是否打开 RViz |
| `frontier_reso` | `2.0` | 去过的边界点周围这么大范围内不再去，m。房间小、拐角多时调小 |

导航参数在 `config/explore.yaml`，叠加在 `xju_pnc` 的 `nav2.yaml` 后面：地图还没建好，所以全局坐标系用 `carto_map`，静态地图用探索节点整理过的 `/explore_map`。

避障除了二维激光，还用深度相机的点云（`explore.yaml` 里的 `camera`），能看到比激光低或者高的东西。仿真里的话题是 `/camera_front/depth/points_sparse`，由 `xju_bridge_node` 抽稀得到；真车换成自己相机的点云，没有相机时不用改。

### 中途控制

```bash
ros2 service call /explore_node/pause std_srvs/srv/Trigger
ros2 service call /explore_node/resume std_srvs/srv/Trigger
ros2 service call /explore_node/cancel std_srvs/srv/Trigger
```

### 注意
- `simple` 场景东墙有一个 0.9 m 宽的门洞通向场景外面。比 1.2 m（`min_length`）短的边界不去，所以小车不会从这里跑出去；把 `min_length` 调小时要留意
- 不要同时运行 `localization_launch.py`、`nav2_launch.py`，会有两份 `map`
- 探索时小车会自己动，在真车上试之前先把速度调低，手边留好急停

### 对应原工程
`explore/launch/explore.launch`
