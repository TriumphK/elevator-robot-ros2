## xju_elevator
乘电梯功能包：给机器人一个目标楼层和位置，它自己叫电梯、选楼层、礼让、进出电梯、换地图，再走到目标位置，不需要人帮忙。某个传感器或者和电梯的通信坏了，自动换备用的办法；实在走不了就停下求助。

### 快速开始

```bash
# 终端 1：五层楼 + 电梯 + 乘客
ros2 launch xju_simu elevator_world_launch.py
# 终端 2：定位、导航、乘电梯
ros2 launch xju_elevator elevator_launch.py
# 终端 3：去五楼的 (0, 0)
ros2 action send_goal --feedback /go_to_floor xju_interfaces/action/GoToFloor "{floor: F5, use_pose: true, pose: {x: 0.0, y: 0.0, yaw: 0.0}}"
```

![在 Gazebo 里乘电梯](../doc/images/elevator.jpg)

### 文件

| 文件 | 作用 | 说明 |
| --- | --- | --- |
| `elevator_launch.py` | 定位 + 导航 + 标签识别 + 乘电梯，一般用它 | [说明](doc/elevator_launch.md) |
| `elevator_nodes_launch.py` | 只有乘电梯的六个节点，定位和导航已经在运行时用 | [说明](doc/elevator_nodes_launch.md) |
| `sensor_guard_node` | 监视每个传感器，坏了换备用的，走不了就停车；身边有人时减速 | [说明](doc/sensor_guard_node.md) |
| `ride_detector_node` | 用 IMU 和气压计判断电梯在不在动、升降了多少 | [说明](doc/ride_detector_node.md) |
| `elevator_link_node` | 和电梯通信：呼梯、选层、按住门，读电梯报告的楼层和门 | [说明](doc/elevator_link_node.md) |
| `floor_manager_node` | 判断在哪一层，换地图，对准位姿 | [说明](doc/floor_manager_node.md) |
| `elevator_coordinator_node` | 乘梯流程，提供动作 `/go_to_floor` | [说明](doc/elevator_coordinator_node.md) |
| `voice_node` | 把机器人说的话念出来 | [说明](doc/voice_node.md) |
| `make_voice.py` | 录音：改了说法、换了楼层以后，重新合成每一句 | [说明](doc/make_voice.md) |
| `elevator_trial.py` | 自动测试：一趟一趟地坐，每趟安排不同的乘客或者故障 | [说明](doc/elevator_trial.md) |

### 一趟乘梯的过程

```mermaid
flowchart LR
    A[去候梯点] --> B[叫电梯] --> C[门开了, 按住门, 让人先出]
    C --> P{里面有没有位置}
    P -- 有 --> D[进去, 靠边停, 掉头朝门] --> E[选楼层, 放开门]
    P -- 没有 --> Q[放电梯走, 等下一趟] --> B
    E --> F[电梯在动] --> G{停了, 是几楼}
    G -- 不是目标楼层 --> E
    G -- 目标楼层, 换地图 --> H[按住门, 让人先走] --> I[出电梯] --> J[去目标位置]
    G -- 判断不出来 --> K[按住门, 看标签和激光] --> G
```

### 怎么操作电梯
三种办法，配置里排在前面的先用，用不了自动换后面的，中途也会换：

| 办法 | 需要什么 | 说明 |
| --- | --- | --- |
| `link` 通信 | 电梯有接口，或者装了梯控 | 最可靠：能按住门，还能知道电梯在几楼。[做法](doc/elevator_link_node.md) |
| `arm` 机械臂按按钮 | 机器人有机械臂，提供动作 `/press_button` | 没有人按住门，门开几秒就关，机器人会离门近一些、动作快一些，没赶上就再按。[做法](../xju_simu/doc/button_arm_node.md) |
| `person` 请人代按 | 有人在旁边 | 默认不用，要用就在配置里加上 |

### 电梯里有人时
- **先出后进**：门开了先等里面的人出来，有人在走动就一直等
- **挑空着的地方停**：轿厢里有 5 个可以停的位置，先用两边的，给别人留出门口。从候梯点看不全，就到门前面看一眼再决定
- **没有位置就等下一趟**，放电梯走，不占着门
- **正好挡着要出去的人**：先出来让他，等他走了再进去。停在旁边，但是他过不去，比如推着轮椅，等 8 s 也会出来让
- **出去时有人挡着**：提示一声，等他让开；等 30 s 还不行就放电梯走，跟着坐一程再回来，不耽误别人
- **候梯点站着人**：换到另一边，或者排在他后面
- **不硬挤**：走到一半位置被别人占了，就换一个或者退回来
- **旁边有人走动**：最快 0.25 m/s；有人突然走到面前就停下，等他走开

### 说什么
自带中文录音，接上喇叭就会说话。平常的一趟：

1. 进去之前：“我要进电梯了，去五楼，请注意。”
2. 中途停靠，有人上下：“我去五楼，还没到，您先请。”
3. 过了四楼：“快到五楼了，我要出电梯，麻烦让一让。”
4. 门一开：“五楼到了，我要出电梯了，请注意。”

另外还有礼让、机械臂要伸出来、挡着人了、出了问题要找工作人员等等，一共 26 句，[每一句什么时候说](doc/elevator_coordinator_node.md#对人说的话)。说法都写在 `config/elevator_voice.yaml` 里，可以自己改。

### 传感器怎么配合

| 要知道的事 | 平时用什么 | 互相怎么核对 |
| --- | --- | --- |
| 自己在哪 | 二维激光 + 里程计（AMCL） | 停下来时用激光和地图对准一次，跑偏了重新定位 |
| 前面有没有障碍 | 二维激光 + 三维激光 | 两种都进代价地图 |
| 电梯在不在动、升降了多少 | IMU + 气压计 | 另外单独用 IMU 算一遍，两边对不上就把结果标成不可信。再和电梯报告的比 |
| 在几楼 | 高度变化 + 电梯报告的楼层 | 门开了以后再看楼层标签，并且用激光和每一层的地图比，几种证据合在一起算概率 |
| 门开没开 | 二维激光 + 电梯报告的门 | 门开着电梯不会动，这时气压计说在动就不信它 |
| 有没有人、哪里有位置 | 二维激光 | |

### 坏了怎么办
断流、卡死（数据一直不变）、数值不合理、数据太旧，都算坏了，一般 1 s 内能发现；恢复正常 2 s 以后重新使用。

| 坏了什么 | 备用办法 | 影响 |
| --- | --- | --- |
| 二维激光 | 从三维激光切出一层顶上，加上前面两个超声波 | 最高 0.4 m/s |
| 二维、三维激光 | 从深度相机切出一层顶上，加上前面两个超声波 | 最高 0.25 m/s，只看得到前面 |
| 三维激光 | 二维激光照常工作 | 看不到比二维激光高或者低的障碍 |
| 相机 | 用高度变化、激光和电梯报告的判断楼层 | 少一种核对的办法 |
| IMU | 断 3 s 以内，自己推算过去；更久就用气压计判断升降 | 晚 2 s 左右知道电梯停了 |
| 气压计，包括漂移 | 用 IMU 判断升降 | 高度误差大一些，靠别的证据核对 |
| IMU 和气压计 | 用电梯报告的楼层和升降 | 少了机器人自己的核对 |
| 和电梯的通信 | 有机械臂就自己按。没有的话：还没进去就等恢复；已经选好楼层就接着坐，提前挪到门口，到了自己判断楼层，趁门开着出去；进去了还没选上，趁门开着出来等；关在里面走不了，请工作人员来看看 | 没有人按住门 |
| 电梯报告的楼层不对 | 和自己测的对不上，就看标签和激光 | |
| IMU、气压计、通信 | 门关上就当作电梯在走，门开了用标签和激光判断楼层 | 门开以后才知道是几楼 |
| 再加上相机 | 同上，只用激光判断 | 各层布置要不一样 |
| 都判断不出是几楼 | 按住门多看一会儿，还不行就让电梯接着走，到下一站再看 | |
| 所有测距传感器，或者里程计 | 立刻停车求助；恢复以后接着走 | 不能走 |

每一种都在仿真里测过，结果见 [验证情况](../doc/verification.md#乘电梯)。

### 目录

| 目录 | 内容 |
| --- | --- |
| `config/elevator.yaml` | 楼层表、怎么操作电梯、停在哪里、电梯尺寸，几个节点共用 |
| `config/elevator_nav.yaml` | 乘电梯时和 `xju_pnc` 不一样的 Nav2 参数 |
| `config/elevator_tag.yaml` | 楼层标签的编号和大小 |
| `config/elevator_voice.yaml` | 机器人说的每一句话 |
| `voice/` | 录音，`index.txt` 写着每一段是哪句话 |
| `include/xju_elevator/` | 算法，不依赖 ROS 通信，都有单元测试 |
| `rviz/elevator.rviz` | RViz 配置 |

算法和对应的文件：

| 文件 | 内容 |
| --- | --- |
| `ride_coordinator.hpp` | 乘梯流程的状态机 |
| `link_monitor.hpp` | 和电梯通信的规则：什么时候发，怎么算断了 |
| `ride_estimator.hpp` | 升降判断的总入口，决定用 IMU 还是气压计 |
| `imm_ride_detector.hpp`、`kalman_5d.hpp` | 用 IMU 判断升降，交互多模型（IMM） |
| `gravity_calibrator.hpp` | 车停着的时候标定重力和噪声 |
| `baro_ride_detector.hpp` | 只用气压计判断升降 |
| `air_pressure.hpp` | 气压差换算成高度，跟着当地的气压变 |
| `frame_timer.hpp` | 两帧数据隔了多久，不受电脑对时影响 |
| `floor_estimator.hpp` | 综合几种证据，算在每一层的概率 |
| `scan_matcher.hpp` | 激光和地图对照，对准位姿 |
| `doorway_monitor.hpp` | 用激光看门、看人、找位置、看路 |
| `sensor_monitor.hpp` | 判断一个传感器是不是正常 |
| `scan_slice.hpp` | 把三维激光、深度图切成一层二维激光 |
| `collision_brake.hpp` | 身边有人走动、快碰上时减速 |
| `prompt_texts.hpp`、`spoken_floor.hpp` | 每一句怎么说，楼层怎么念 |
| `voice_queue.hpp` | 几句话挤在一起时，先说哪一句 |
| `child_process.hpp` | 运行播放程序 |

### 编译和测试

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to xju_elevator xju_simu
colcon test --packages-select xju_elevator && colcon test-result --verbose
```

### 来源
升降检测的 IMM 算法、电梯调度员模式和换地图的做法来自以前写的功能包 `elevator_floor_switch`，这里重新整理过，改掉了复核时发现的 5 处问题：同一个气压读数用了多次、换图失败以后还留着旧的请求、出了轿厢还用轿厢里的位姿、`load_map` 没有超时、进梯反复失败也不会放弃。

`imm_ride_detector.hpp` 和 `gravity_calibrator.hpp` 是那个包 v0.3 的版本，搬过来以后和原来的逐帧比过，结果相同。

那个包里还有两样没有搬过来：用加速度阈值判断升降的检测器，IMM 比它可靠；维特 IMU 的串口驱动，真车上用厂家的驱动，或者单独编译那个包。
