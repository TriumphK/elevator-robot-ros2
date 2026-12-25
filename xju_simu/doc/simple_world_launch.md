## simple_world_launch.py
最简单的室内场景加差速小车。建图、定位、导航、录路径、二维码停靠都先在这里跑。右上房间北墙 (8.0, 9.47) 处贴着一块 11 cm 见方的二维码板，编号 8、9、10。

### 运行

```bash
ros2 launch xju_simu simple_world_launch.py
```

另开一个终端遥控小车：

```bash
ros2 run xju_simu teleop_key
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `x_pos` | `0.0` | 小车初始位置，单位 m |
| `y_pos` | `0.0` | 同上 |
| `z_pos` | `0.07` | 轮子半径是 0.07 m，这个高度刚好着地 |
| `gui` | `true` | `false` 时不开 Gazebo 界面 |

话题和常见问题见 [gz_world_launch.md](gz_world_launch.md)。

### 和其他功能包配合

| 想做什么 | 再运行 |
| --- | --- |
| 建图 | `ros2 launch xju_slam mapping_launch.py` |
| 只看定位 | `ros2 launch xju_slam localization_launch.py` |
| 点到点导航 | `ros2 launch xju_pnc nav2_launch.py` |
| 导航 + 任务状态机 | `ros2 launch xju_pnc nav2_task_launch.py` |
| 识别二维码 | `ros2 launch xju_perception xju_bundle_launch.py` |

现成的地图是 `xju_slam/map/simple.yaml`，小车从原点出发时和地图原点重合。

### 对应原工程
`simu/launch/simple_world.launch`、`simu/worlds/simple.world`
