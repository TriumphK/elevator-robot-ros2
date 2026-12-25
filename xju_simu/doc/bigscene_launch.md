## bigscene_launch.py
面积最大的室内场景加差速小车，适合测试长距离导航和大地图建图。

### 运行

```bash
ros2 launch xju_simu bigscene_launch.py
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
现成的地图是 `xju_slam/map/complex.yaml`，三维地图是 `complex.bt`：

```bash
ros2 launch xju_pnc nav2_launch.py map:=complex.yaml
```

### 对应原工程
`simu/launch/bigscene.launch`、`simu/worlds/bigscene.world`
