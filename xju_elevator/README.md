## xju_elevator
乘电梯功能包：给机器人一个目标楼层和位置，它自己去候梯点、请人按电梯、礼让、进出电梯、换地图，再走到目标位置。某个传感器坏了自动换备用的办法，实在走不了就停下求助。

机器人没有机械臂，按钮由现场的人代按（“电梯调度员”），机器人用语音或者屏幕提示他。

### 快速开始

```bash
# 终端 1：三层楼 + 电梯 + 调度员 + 乘客
ros2 launch xju_simu elevator_world_launch.py
# 终端 2：定位、导航、乘电梯
ros2 launch xju_elevator elevator_launch.py
# 终端 3：去三楼的 (0, 0)
ros2 action send_goal --feedback /go_to_floor xju_interfaces/action/GoToFloor "{floor: F3, use_pose: true, pose: {x: 0.0, y: 0.0, yaw: 0.0}}"
```

![在 Gazebo 里乘电梯](../doc/images/elevator.jpg)

### 文件

| 文件 | 作用 | 说明 |
| --- | --- | --- |
| `elevator_launch.py` | 定位 + 导航 + 标签识别 + 乘电梯，一般用它 | [说明](doc/elevator_launch.md) |
| `elevator_nodes_launch.py` | 只有乘电梯的四个节点，定位和导航已经在运行时用 | [说明](doc/elevator_nodes_launch.md) |
| `sensor_guard_node` | 监视每个传感器，坏了换备用的，走不了就停车 | [说明](doc/sensor_guard_node.md) |
| `ride_detector_node` | 用 IMU 和气压计判断电梯在不在动、升降了多少 | [说明](doc/ride_detector_node.md) |
| `floor_manager_node` | 判断在哪一层，换地图，对准位姿 | [说明](doc/floor_manager_node.md) |
| `elevator_coordinator_node` | 乘梯流程，提供动作 `/go_to_floor` | [说明](doc/elevator_coordinator_node.md) |
| `elevator_trial.py` | 自动测试：一趟一趟地坐，每趟让不同的传感器出故障 | [说明](doc/elevator_trial.md) |

### 一趟乘梯的过程

```mermaid
flowchart LR
    A[去候梯点] --> B[请人叫电梯] --> C[门开了, 让人先出] --> D[进电梯, 掉头朝门]
    D --> E[请人按楼层] --> F[电梯在动] --> G{停了, 是几楼}
    G -- 不是目标楼层 --> E
    G -- 目标楼层, 换地图 --> H[等门开, 让人先走] --> I[出电梯] --> J[去目标位置]
    G -- 判断不出来 --> K[等门开看标签和激光, 还不行就问人] --> G
```

### 传感器怎么配合

| 要知道的事 | 平时用什么 | 互相怎么核对 |
| --- | --- | --- |
| 自己在哪 | 二维激光 + 里程计（AMCL） | 停下来时用激光和地图对准一次，跑偏了重新定位 |
| 前面有没有障碍 | 二维激光 + 三维激光 | 两种都进代价地图 |
| 电梯在不在动、升降了多少 | IMU + 气压计 | 另外单独用 IMU 算一遍，两边对不上就把结果标成不可信 |
| 在几楼 | 高度变化 | 门开了以后再看楼层标签，并且用激光和每一层的地图比，三种证据合在一起算概率 |
| 门开没开、有没有人 | 二维激光 | 门开着电梯不会动，这时气压计说在动就不信它 |

### 传感器坏了怎么办
断流、卡死（数据一直不变）、数值不合理、数据太旧，都算坏了，一般 1 s 内能发现；恢复正常 2 s 以后重新使用。

| 坏了的传感器 | 备用办法 | 影响 |
| --- | --- | --- |
| 二维激光 | 从三维激光切出一层顶上，加上前面两个超声波 | 最高 0.4 m/s |
| 二维、三维激光 | 从深度相机切出一层顶上，加上前面两个超声波 | 最高 0.25 m/s，只看得到前面 |
| 三维激光 | 二维激光照常工作 | 看不到比二维激光高或者低的障碍 |
| 相机 | 用高度变化和激光判断楼层 | 少一种核对的办法 |
| IMU | 用气压计判断升降 | 晚 2 到 3 s 知道电梯停了 |
| 气压计，包括漂移 | 用 IMU 判断升降 | 高度误差大一些，靠标签和激光核对 |
| IMU 和气压计 | 门关上就当作电梯在走，门开了用标签和激光判断楼层 | 门开以后才知道是几楼 |
| IMU、气压计、相机 | 同上，只用激光判断 | 各层布置要不一样 |
| 几种办法都判断不出楼层 | 问人：“我不确定现在是几楼” | 需要人回答 |
| 所有测距传感器，或者里程计 | 立刻停车，请人帮忙；恢复以后接着走 | 不能走 |

每一种都在仿真里测过，结果见 [验证情况](../doc/verification.md#乘电梯)。

### 目录

| 目录 | 内容 |
| --- | --- |
| `config/elevator.yaml` | 楼层表、电梯尺寸、候梯点，四个节点共用 |
| `config/elevator_nav.yaml` | 乘电梯时和 `xju_pnc` 不一样的 Nav2 参数 |
| `config/elevator_tag.yaml` | 楼层标签的编号和大小 |
| `include/xju_elevator/` | 算法，不依赖 ROS 通信，都有单元测试 |
| `rviz/elevator.rviz` | RViz 配置 |

算法和对应的文件：

| 文件 | 内容 |
| --- | --- |
| `ride_coordinator.hpp` | 乘梯流程的状态机 |
| `ride_estimator.hpp` | 升降判断的总入口，决定用 IMU 还是气压计 |
| `imm_ride_detector.hpp`、`kalman_5d.hpp` | 用 IMU 判断升降，交互多模型（IMM） |
| `baro_ride_detector.hpp` | 只用气压计判断升降 |
| `floor_estimator.hpp` | 综合几种证据，算在每一层的概率 |
| `scan_matcher.hpp` | 激光和地图对照，对准位姿 |
| `doorway_monitor.hpp` | 用激光看门、看人、看路 |
| `sensor_monitor.hpp` | 判断一个传感器是不是正常 |
| `scan_slice.hpp` | 把三维激光、深度图切成一层二维激光 |

### 编译和测试

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to xju_elevator xju_simu
colcon test --packages-select xju_elevator && colcon test-result --verbose
```

### 来源
升降检测的 IMM 算法、电梯调度员模式和换地图的做法来自以前写的功能包 `elevator_floor_switch` v0.2，这里重新整理过，改掉了复核时发现的 5 处问题：同一个气压读数用了多次、换图失败以后还留着旧的请求、出了轿厢还用轿厢里的位姿、`load_map` 没有超时、进梯反复失败也不会放弃。

那个包里还有两样没有搬过来：用加速度阈值判断升降的检测器，IMM 比它可靠；维特 IMU 的串口驱动，真车上用厂家的驱动，或者单独编译那个包。
