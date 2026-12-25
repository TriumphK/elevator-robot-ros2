## vslam_world_launch.py
20 m × 20 m 的房间，四面墙贴满画，给视觉 SLAM 提供纹理。

### 运行

```bash
ros2 launch xju_simu vslam_world_launch.py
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
| ORB-SLAM3 单目 | `ros2 launch xju_slam xju_orb_mono_launch.py vocabulary:=...` |
| ORB-SLAM3 RGB-D | `ros2 launch xju_slam xju_orb_rgbd_launch.py vocabulary:=...` |
| RTAB-Map | `ros2 launch xju_slam xju_rtabmap_launch.py` |

图像是 1280×720，场景里有三十多张贴图，第一次加载要等一会儿。

### 对应原工程
`simu/launch/vslam_world.launch`。房间模型 Indoor20x20 的作者是 sy.chen
