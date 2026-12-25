## apartment_launch.py
公寓场景加差速小车，有桌椅、柜子和各种杂物，路比较窄。

### 运行

```bash
ros2 launch xju_simu apartment_launch.py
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
现成的地图是 `xju_slam/map/apartment.yaml`，三维地图是 `apartment.bt`。导航时要指明用哪张地图：

```bash
ros2 launch xju_pnc nav2_launch.py map:=apartment.yaml
```

原场景里有几个模型要联网下载（垃圾桶、路锥、大理石桌等），这里换成了同尺寸的圆柱和方块，离线也能加载。

### 对应原工程
`simu/launch/apartment.launch`、`simu/worlds/apartment.world`
