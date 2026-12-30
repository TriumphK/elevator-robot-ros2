## sensor_guard_node
监视每个传感器，坏了就换备用的，走不了就停车；身边有人走动时放慢，快碰到就停下。定位、导航、看门都只用它发布的 `/scan`，所以换传感器时它们不用改。

### 运行
[elevator_launch.py](elevator_launch.md) 已经启动它。单独运行：

```bash
ros2 run xju_elevator sensor_guard_node --ros-args -p use_sim_time:=true
```

### 怎么算坏了

| 情况 | 判断方法 |
| --- | --- |
| 断流 | 超过一段时间没有数据，见下面的 `_timeout` 参数 |
| 卡死 | 数据还在来，内容却一个字节都不变。真实的传感器都有噪声，不会这样。相机和里程计停着时本来就不变，只在车动的时候检查 |
| 不合理 | 激光几乎没有有效的点（被挡住了）、IMU 测到的重力差了 1.5 m/s² 以上、气压突然跳变、里程计跳变，或者让车走车却不动 |
| 太旧 | 时间戳比现在晚了 `max_age` 以上，多半是驱动或者网络堵住了 |

变坏马上生效，恢复要连续正常 2 s。

### 换成什么

| `/scan` 的来源 | 什么时候用 | 限速 |
| --- | --- | --- |
| 二维激光 | 平时 | 不限 |
| 三维激光离地 0.1 到 1.2 m 的一层 | 二维激光坏了 | 0.4 m/s |
| 深度相机同样高度的一层 | 二维、三维激光都坏了 | 0.25 m/s |
| 没有 | 三种都坏了 | 停车 |

- 切出来的一层里，能看到更远处的方向填 `inf`，表示前面是空的；没有数据的方向填 `nan`，表示不知道，不会被当成没有障碍
- 三维激光正常时，切出来的一层也一直发到 `/scan_around`。它四周都看得到，[乘梯流程](elevator_coordinator_node.md#人优先) 用它看身后有没有人想出去。没有人订阅就不切
- 二维激光坏了以后，前面两个超声波小于 `ultrasonic_stop` 就不再往前走
- 三维激光坏了，给代价地图发一帧空的点云，免得它一直拿最后一帧当真
- 里程计坏了马上停车。断一小会儿只是停一下，超过 `pause_delay` 才在 `sensor_health` 里报告不能走，由乘梯流程去求助

### 身边有人走动时减速
看得到的障碍，导航会绕开。有人突然走过来时，导航来不及重新规划，由这里减速：

- **怎么知道有人在动**：0.3 s 前还是空的地方，现在有了东西，而且离车体不到 `person_distance`。1 s 没有再看到，就算没有人在动
- **有人在动**：最快 `person_speed`。按现在的速度往前推 `brake_time` 秒，车体会碰到东西就再减，越近越慢，离他 `brake_margin` 停下。后退、转开不受影响
- **没有人在动**：不管，障碍由导航避开，在轿厢里转身不会被墙拦住

线速度和角速度一起降，走的路线不变。车体的形状写在 `include/xju_elevator/collision_brake.hpp`，和 `xju_pnc/config/nav2.yaml` 的 `footprint` 一样，换了底盘两边都要改。

### 看身后
[倒着进轿厢](elevator_coordinator_node.md#倒着进) 时，乘梯流程往 `/look_back` 发 `true`，这里才订阅后相机，平时不占带宽：

- 后相机的深度图也切成离地 0.1 到 1.2 m 的一层，发到 `/scan_back`，看门、看人用；同样的内容变成点云发到 `/obstacle_points_back`，代价地图用。三维激光装得高，身后近处矮的东西看不到，后相机看得到
- 倒车时，身后有人走动也放慢、快碰到就停，做法和前面一样，后相机和三维激光看到的都算
- 后相机和三维激光都没有数据，最多倒 `blind_speed`，等于停下，由乘梯流程决定转过来还是出来
- 后相机关了、坏了，发一帧什么都不知道的，免得代价地图一直拿最后一帧当真
- 代价地图不能直接用 `/scan_back`：Nav2 1.3.14 的障碍层里，几路 `LaserScan` 共用一个没有加锁的缓存，两路大小不一样时，偶尔会让 `controller_server` 或者 `planner_server` 崩溃（[别人也遇到过](https://github.com/ros-navigation/navigation2/pull/6587)，到 2026-12-29 Nav2 各个版本都还没有改）。点云不用那个缓存

装在哪里都行，要在 URDF 里写上两个坐标系：相机自己的，和同一个位置上水平朝后的 `camera_back_scan`。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `base_frame` | `base_link` | 车体坐标系 |
| `back_scan_frame` | `camera_back_scan` | 后相机切出来的一层放在哪个坐标系，要求水平 |
| `blind_speed` | 0.05 | 看不到身后时最多倒多快 m/s |
| `depth_scan_frame` | `laser_link` | 深度相机切出来的一层放在哪个坐标系，要求水平 |
| `lidar3d_speed` | 0.4 | 用三维激光时最快多少 m/s |
| `depth_speed` | 0.25 | 用深度相机时最快多少 m/s |
| `pause_delay` | 3.0 | 不能走多久以后才报告 s |
| `max_age` | 1.0 | 数据最多晚到多久 s，0 表示不检查。传感器的时钟和电脑没有对准时要设成 0 |
| `ultrasonic_stop` | 0.1 | 超声波小于它就不再往前走 m |
| `brake_margin` | 0.05 | 有人走到面前时，离他多远停下 m |
| `brake_time` | 0.8 | 往前推多久 s，越大减速越早 |
| `person_distance` | 0.6 | 有人在离车体这么近的地方走动就放慢 m |
| `person_speed` | 0.25 | 有人在旁边走动时最快多少 m/s |
| `min_height` | 0.1 | 切哪一层：离地最低 m |
| `max_height` | 1.2 | 离地最高 m |
| `base_height` | 0.07 | `base_link` 离地多高 m |
| `depth_range` | 4.5 | 深度相机最远用到多少 m |
| `laser_timeout` | 0.5 | 二维激光多久没有数据算断流 s |
| `lidar3d_timeout` | 0.6 | 三维激光 |
| `depth_timeout` | 1.5 | 深度图 |
| `camera_timeout` | 2.0 | 彩色图像 |
| `back_camera_timeout` | 1.5 | 后相机的深度图 |
| `imu_timeout` | 0.3 | IMU |
| `barometer_timeout` | 1.0 | 气压计 |
| `odom_timeout` | 0.4 | 里程计 |

### 话题

| 话题 | 类型 | 方向 |
| --- | --- | --- |
| `/scan_front` | `sensor_msgs/LaserScan`，二维激光 | 订阅 |
| `/vlp_points` | `sensor_msgs/PointCloud2`，三维激光 | 订阅 |
| `/camera_front/image` | `sensor_msgs/Image` | 订阅，只看好不好 |
| `/camera_front/depth/image`、`/camera_front/camera_info` | 深度图和内参 | 两种激光都坏了才订阅 |
| `/look_back` | `std_msgs/Bool`，要不要看身后 | 订阅 |
| `/camera_back/depth/image`、`/camera_back/camera_info` | 后相机的深度图和内参 | 要看身后才订阅 |
| `/ultra_left_front`、`/ultra_right_front` | `sensor_msgs/Range` | 二维激光坏了才订阅 |
| `/imu` | `sensor_msgs/Imu` | 订阅，只看好不好 |
| `/air_pressure` | `sensor_msgs/FluidPressure` | 订阅，只看好不好 |
| `/odom` | `nav_msgs/Odometry` | 订阅，只看好不好 |
| `/cmd_vel_smoothed` | `geometry_msgs/Twist`，Nav2 给的速度 | 订阅 |
| `/scan` | `sensor_msgs/LaserScan`，给定位、导航、看门用 | 发布 |
| `/obstacle_points` | `sensor_msgs/PointCloud2`，给代价地图用 | 发布 |
| `/scan_around` | `sensor_msgs/LaserScan`，三维激光切出来的一圈，看身后的人用 | 发布 |
| `/scan_back` | `sensor_msgs/LaserScan`，后相机切出来的一层，倒着进轿厢时看门、看人用 | 发布 |
| `/obstacle_points_back` | `sensor_msgs/PointCloud2`，同样的内容，给代价地图用 | 发布 |
| `/cmd_vel` | `geometry_msgs/Twist`，给底盘 | 发布 |
| `/speed_limit` | `nav2_msgs/SpeedLimit`，让 Nav2 按限速规划 | 发布 |
| `/sensor_health` | `xju_interfaces/SensorHealth` | 发布 |

### 试一下

```bash
ros2 topic echo /sensor_health
# 另一个终端，让二维激光断流
ros2 service call /set_fault xju_interfaces/srv/SetFault "{sensor: laser, mode: drop}"
```

终端里先出现 `Sensor laser fails, no data.`，再出现 `Scan source is lidar3d now.`。
