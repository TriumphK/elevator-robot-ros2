## gz_world_launch.py
启动 Gazebo、生成小车、桥接话题。其他场景的 launch 都是用不同参数包含它，一般不用直接运行；想自己组合场景和车型时用它。

### 运行

```bash
# 默认：简单室内场景 + 差速小车
ros2 launch xju_simu gz_world_launch.py

# 公寓场景，小车放在 (1, -1)
ros2 launch xju_simu gz_world_launch.py world:=apartment.sdf x_pos:=1.0 y_pos:=-1.0

# 没有显示器的机器，只跑服务端
ros2 launch xju_simu gz_world_launch.py gui:=false
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `world` | `simple.sdf` | `worlds` 目录下的文件名 |
| `model` | `xju_model.urdf.xacro` | `urdf` 目录下的文件名 |
| `model_args` | 空 | 传给车型文件的 xacro 参数，比如 `camera_rate:=5` |
| `bridge_config` | `bridge_diff.yaml` | `config` 目录下的桥接配置，要和车型对应 |
| `x_pos` | `0.0` | 小车初始位置，单位 m |
| `y_pos` | `0.0` | 同上 |
| `z_pos` | `0.07` | 轮子半径是 0.07 m，这个高度刚好着地 |
| `gui` | `true` | `false` 时不开界面，雷达和相机照样有数据 |
| `gui_config` | 空 | Gazebo 界面配置的完整路径，主要是视角。空的用默认的 |
| `bridge_node` | `true` | 是否启动 [xju_bridge_node](xju_bridge_node.md) |

车型和桥接配置要一起换：

| 车型 | `model` | `bridge_config` |
| --- | --- | --- |
| 差速 | `xju_model.urdf.xacro` | `bridge_diff.yaml` |
| 阿克曼 | `xju_ackermann_model.urdf.xacro` | `bridge_ackermann.yaml` |
| 三轮 | `xju_tricycle_model.urdf.xacro` | `bridge_tricycle.yaml` |

差速小车能用 `model_args` 改的有 `camera_rate`（帧率，默认 10）、`camera_width`、`camera_height`（默认 1280、720）、`camera_noise`（噪声的标准差，画面最亮是 1，默认 0）：

```bash
ros2 launch xju_simu gz_world_launch.py model_args:="camera_rate:=5 camera_width:=640 camera_height:=360"
```

阿克曼和三轮还需要加载控制器，直接用 [ackermann_launch.py](ackermann_launch.md)、[tricycle_launch.py](tricycle_launch.md) 更方便。

### 启动的节点
- `gz sim`：Gazebo，关掉它的窗口时整个 launch 一起退出
- `robot_state_publisher`：由 URDF 发布 `/robot_description` 和车上各个传感器的 TF
- `ros_gz_sim create`：把小车放进场景，放好就退出，属于正常现象
- `gz_bridge`：按 `bridge_config` 转发话题
- `xju_bridge`

### 话题

| 话题 | 类型 | 差速 | 阿克曼 | 三轮 |
| --- | --- | --- | --- | --- |
| `/clock` | `rosgraph_msgs/Clock` | ✓ | ✓ | ✓ |
| `/odom`、`/tf` | `nav_msgs/Odometry` 等 | ✓ | ✓ | ✓ |
| `/imu` | `sensor_msgs/Imu` | ✓ | ✓ | ✓ |
| `/scan` | `sensor_msgs/LaserScan`，10 Hz | 1387 线，±111° | 1800 线，360° | 无 |
| `/vlp_points` | `sensor_msgs/PointCloud2`，16 线 10 Hz | ✓ | 无 | ✓ |
| `/camera_front/image`、`/camera_front/depth/image`、`/camera_front/depth/points` | 深度相机，1280×720 10 Hz | ✓ | 无 | 无 |
| `/camera_front/depth/points_sparse` | 上面的点云抽稀以后的，给代价地图用，由 `xju_bridge` 发布 | ✓ | 无 | 无 |
| `/ultra_left_front` 等 4 个 | `sensor_msgs/Range` | ✓ | 无 | 无 |
| `/cmd_vel`（订阅） | `geometry_msgs/Twist` | Gazebo 直接用 | 经过 `twist_to_ackermann` | 经过 `twist_to_ackermann` |

差速小车的相机和 `/vlp_points` 没有人订阅时不渲染，仿真能快很多。有节点订阅，或者在 RViz 里打开显示以后，1 s 左右开始有数据。不想这样就把 `bridge_diff.yaml` 里的 `lazy: true` 去掉。

`/odom` 是仿真真值，没有打滑和累计误差，和原工程一样。想看由轮速推算的里程计，差速小车在 Gazebo 一侧有 `wheel_odom`，需要的话在 `bridge_diff.yaml` 里加一条。

### 正常现象
Gazebo 里出现场景和小车，另开终端能看到数据：

```bash
ros2 topic hz /scan          # 10 Hz 左右，电脑慢时会低一些
rviz2 -d $(ros2 pkg prefix --share xju_simu)/rviz/xju.rviz
```

### 常见问题
- **Gazebo 黑屏或者一启动就退出**：多半是显卡驱动不支持 OGRE 2，先单独运行 `gz sim shapes.sdf` 确认 Gazebo 自己能不能用。虚拟机里可以试 `export LIBGL_ALWAYS_SOFTWARE=1`，会很慢。
- **没有 `/scan`、点云、图像，`/odom` 正常**：这三种传感器靠显卡渲染，原因同上。
- **相机图像、点云一秒只有一帧，或者一直收不到**：一帧图像 2.8 MB，一帧点云 29 MB，按 best effort（`SensorDataQoS`）订阅时绝大部分会丢，改成 reliable 就是完整的 10 Hz。RViz 里是显示项的 Reliability Policy。只用来避障的话，订阅 `/camera_front/depth/points_sparse`，两种方式都不丢。
- **小车没出现**：看终端里 `create` 的输出。场景的名字固定是 `default`，自己做的场景也要叫这个名字。
- **按了运行但是 TF 时间对不上**：所有节点都要用仿真时间，自己另外启动的节点加上 `--ros-args -p use_sim_time:=true`。
