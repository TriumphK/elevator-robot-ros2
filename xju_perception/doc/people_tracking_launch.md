## people_tracking_launch.py
行人跟踪：三维定位 + 感知，只保留人大小的物体。

### 先安装
用到 `lidar_localization_ros2`，要从源码编译，步骤见 [lidar_localization_launch.py](../../xju_slam/doc/lidar_localization_launch.md)。不想装它时，可以自己启动别的定位，再单独运行感知：

```bash
ros2 launch xju_slam localization_3d_launch.py rviz:=false
ros2 launch xju_perception perception_launch.py params_file:=$(ros2 pkg prefix --share xju_perception)/config/people.yaml
```

### 运行

```bash
# 终端 1
ros2 launch xju_simu simple_world_launch.py
# 终端 2
ros2 launch xju_perception people_tracking_launch.py
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `rviz` | `true` | 是否打开 RViz |

`config/people.yaml` 和通用感知的区别：在 `map` 坐标系下跟踪；物体长宽 0.2 到 2 m、高 0.3 到 2 m 才算；一类至少 10 个点。

### 注意
只按大小判断，不认识是不是人，差不多大的箱子也会留下。需要真正的行人检测时要另外接视觉模型。

### 对应原工程
`perception/launch/hdl_people_tracking.launch`
