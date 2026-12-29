## elevator-robot-ros2
会自己乘电梯的移动机器人，ROS 2 仿真和导航工程。

- **乘电梯**：给一个目标楼层和位置，机器人自己叫电梯、选楼层、进出电梯、换地图，再走到目标位置，不需要人帮忙。操作电梯靠和电梯通信，或者用机械臂按按钮；电梯里有人就让人先走、挑空着的地方停、满了等下一趟；进出电梯会用中文说一声自己去几楼、要出来了。传感器或者通信坏了自动换备用的办法，实在走不了就停下求助，见 [xju_elevator](xju_elevator/README.md)
- **派活和充电**：一台或者几台机器人，哪台做哪件、先做哪件、什么时候充电，自动安排。有两种单独的算法，二选一：调好的规则，见 [xju_scheduler](xju_scheduler/README.md)；强化学习训练出来的网络，见 [xju_rl_scheduler](xju_rl_scheduler/README.md)
- **建图、定位、导航、覆盖清扫、感知**：把 ROS 1 工程 [xju-robot](https://github.com/TriumphK/xju-robot) 的全部功能按 ROS 2 的规范重新写了一遍

代码写法参照 [Learning_ROS2_Foxy_FromZXZ](https://github.com/TriumphK/Learning_ROS2_Foxy_FromZXZ)。每个 launch 和可执行程序都有一份 md 说明，放在各功能包的 `doc/` 目录下。

### 运行效果

![乘电梯](doc/images/elevator.jpg)

| Gazebo 仿真 | 走录好的路径 | 沿车道行驶 |
| --- | --- | --- |
| ![Gazebo 仿真](doc/images/gazebo.jpg) | ![走录好的路径](doc/images/follow_path.jpg) | ![沿车道行驶](doc/images/traffic.jpg) |
| **三维定位** | **动态目标跟踪** | **RTAB-Map 建图** |
| ![三维定位](doc/images/localization_3d.jpg) | ![动态目标跟踪](doc/images/perception.jpg) | ![RTAB-Map 建图](doc/images/rtabmap.jpg) |

### 环境
- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic

### 安装和编译

```bash
# ROS 2 和 Gazebo
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-dev-tools

# 下载
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/TriumphK/elevator-robot-ros2.git

# 装依赖，编译
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
sudo rosdep init    # 以前执行过就跳过
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

内存小于 8 GB 时，编译加上 `--parallel-workers 2`。

### 快速开始

```bash
# 终端 1：仿真
ros2 launch xju_simu simple_world_launch.py
# 终端 2：定位 + 导航 + 任务
ros2 launch xju_pnc nav2_task_launch.py
```

在 RViz 里点 2D Goal Pose，小车就会过去。让它走一条录好的路径：

```bash
ros2 service call /xju_task xju_interfaces/srv/XjuTask "{type: 0, command: 0, path_name: path_20221111_220337}"
```

乘电梯，换成下面三条：

```bash
# 终端 1：五层楼、电梯、乘客
ros2 launch xju_simu elevator_world_launch.py
# 终端 2：定位 + 导航 + 乘电梯
ros2 launch xju_elevator elevator_launch.py
# 终端 3：去五楼
ros2 action send_goal --feedback /go_to_floor xju_interfaces/action/GoToFloor "{floor: F5}"
```

### 想做什么，运行什么

| 想做什么 | 先启动仿真 | 再运行 | 说明 |
| --- | --- | --- | --- |
| 二维建图 | `xju_simu simple_world_launch.py` | `xju_slam mapping_launch.py` | [md](xju_slam/doc/mapping_launch.md) |
| Cartographer 建图 | 同上 | `xju_slam carto_launch.py` | [md](xju_slam/doc/carto_launch.md) |
| 自主探索建图 | 同上 | `xju_explore explore_launch.py` | [md](xju_explore/doc/explore_launch.md) |
| 二维定位 | 同上 | `xju_slam localization_launch.py` | [md](xju_slam/doc/localization_launch.md) |
| 三维定位 | 同上 | `xju_slam localization_3d_launch.py` | [md](xju_slam/doc/localization_3d_launch.md) |
| 点到点导航 | 同上 | `xju_pnc nav2_launch.py` | [md](xju_pnc/doc/nav2_launch.md) |
| 录路径、走路径、覆盖清扫 | 同上 | `xju_pnc nav2_task_launch.py` | [md](xju_pnc/doc/state_machine_node.md) |
| 虚拟墙、禁行区 | 同上 | 同上 | [md](xju_costmap_plugins/doc/keep_out_layer.md) |
| 二维码停靠 | 同上 | 同上，加 `xju_perception xju_bundle_launch.py` | [md](xju_perception/doc/xju_bundle_launch.md) |
| 沿车道行驶 | `xju_simu traffic_world_launch.py` | `xju_pnc nav2_task_launch.py map:=traffic.yaml` | [md](xju_simu/doc/traffic_world_launch.md) |
| 阿克曼小车导航 | `xju_simu ackermann_launch.py teleop:=false` | `xju_pnc nav2_ackermann_launch.py` | [md](xju_pnc/doc/nav2_ackermann_launch.md) |
| 三轮车导航 | `xju_simu tricycle_launch.py teleop:=false` | `xju_pnc nav2_tricycle_launch.py` | [md](xju_pnc/doc/nav2_tricycle_launch.md) |
| 动态目标跟踪 | `xju_simu bigscene_launch.py` | `xju_pnc dynamic_objects_launch.py`、`xju_perception perception_launch.py` | [md](xju_perception/doc/perception_launch.md) |
| 乘电梯 | `xju_simu elevator_world_launch.py` | `xju_elevator elevator_launch.py` | [md](xju_elevator/doc/elevator_launch.md) |
| 用机械臂按电梯 | `xju_simu elevator_world_launch.py arm:=true` | 同上 | [md](xju_simu/doc/button_arm_node.md) |
| 有人、传感器坏了、通信断了还能不能乘电梯 | `xju_simu elevator_world_launch.py` | 同上，加 `ros2 run xju_elevator elevator_trial.py` | [md](xju_elevator/doc/elevator_trial.md) |
| 按规则给机器人派活、安排充电 | `xju_simu elevator_world_launch.py` | `xju_elevator elevator_launch.py`、`xju_scheduler scheduler_launch.py sim_battery:=true` | [md](xju_scheduler/doc/scheduler_launch.md) |
| 用强化学习派活、安排充电 | 同上 | `xju_elevator elevator_launch.py`、`xju_rl_scheduler rl_scheduler_launch.py sim_battery:=true` | [md](xju_rl_scheduler/doc/rl_scheduler_launch.md) |
| 几台机器人一起工作一天，比较两种派法 | 不用启动 | `xju_scheduler fleet_sim_launch.py` 或者 `xju_rl_scheduler rl_fleet_sim_launch.py` | [md](xju_rl_scheduler/doc/rl_fleet_sim_launch.md) |
| 改机器人说的话、换个声音 | 不用启动 | `ros2 run xju_elevator make_voice.py` | [md](xju_elevator/doc/make_voice.md) |
| 视觉 SLAM | `xju_simu vslam_world_launch.py` | `xju_slam xju_rtabmap_launch.py` | [md](xju_slam/doc/xju_rtabmap_launch.md) |

除了写明 `ros2 run` 的，命令都是 `ros2 launch 包名 文件名`。

### 常见问题
- **Nav2 或者定位偶尔启动不完**：终端停在 `Activating planner_server` 这样的一行不动，或者报 `async_send_request failed`。这是 ROS 2 默认的 Fast DDS 在电脑很忙时偶尔丢掉服务的答复，[Nav2 的 issue](https://github.com/ros-navigation/navigation2/issues/3033) 里有同样的情况。关掉重新启动就好；经常遇到就换成 Cyclone DDS，所有终端都要设置：

  ```bash
  sudo apt install ros-jazzy-rmw-cyclonedds-cpp
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  ```

- **相机图像、点云丢帧**：见 [gz_world_launch.md](xju_simu/doc/gz_world_launch.md#常见问题)
- **Gazebo 黑屏、没有激光数据**：同上，多半是显卡驱动的问题

### 功能包

| 功能包 | 作用 | 原来 |
| --- | --- | --- |
| [xju_interfaces](xju_interfaces/README.md) | 消息、服务和动作 | 分散在各个包里 |
| [xju_elevator](xju_elevator/README.md) | 乘电梯：和电梯通信、流程、礼让、语音播报、楼层判断、传感器监视和备用方案 | 无 |
| [xju_scheduler](xju_scheduler/README.md) | 按规则给机器人派活、安排充电；调度的公共部分、快速仿真、虚拟机队 | 无 |
| [xju_rl_scheduler](xju_rl_scheduler/README.md) | 用强化学习给机器人派活、安排充电，和 `xju_scheduler` 二选一 | 无 |
| [xju_gz_plugins](xju_gz_plugins/README.md) | 能载人载车的电梯，Gazebo 插件 | 无 |
| [xju_simu](xju_simu/README.md) | 场景、三种车型、遥控 | `simu` |
| [xju_slam](xju_slam/README.md) | 建图、定位、地图 | `slam` |
| [xju_pnc](xju_pnc/README.md) | 导航、任务状态机 | `pnc` |
| [xju_costmap_plugins](xju_costmap_plugins/README.md) | 虚拟墙、禁行区图层 | 作者修改的 `costmap_2d` |
| [coverage_path_planner](coverage_path_planner/README.md) | 全覆盖路径规划 | `coverage_path_planner` |
| [xju_explore](xju_explore/README.md) | 自主探索 | `explore` |
| [xju_perception](xju_perception/README.md) | 点云感知、二维码 | `perception` |
| [amcl3d](amcl3d/README.md) | 三维粒子滤波定位 | `thirdparty/amcl3d` |
| [video_recorder](video_recorder/README.md) | 行车记录仪 | `tools/video_recorder` |
| `xju_robot` | 元功能包，`colcon build --packages-up-to xju_robot` 编译全部 | 无 |

更多内容：
- [和 xju-robot 的对应关系、改了哪些问题](doc/migration.md)
- [验证情况](doc/verification.md)
- [思路和取舍：试过什么、为什么这样做](doc/design_notes.md)

### 下一步
乘电梯现在只在仿真里跑通了，真车、真的电梯和真的机械臂都还没有试过。建议按这个顺序：
1. 只装 IMU 和气压计，让人推着或者抱着坐几趟，看升降和楼层判断得准不准，[做法](xju_elevator/doc/elevator_launch.md#换成自己的楼)
2. 每一层建图、贴标签、写配置，让机器人在大厅里走一走，看定位和看门对不对
3. 问物业和电梯厂家能不能开通接口，把它转成机器人用的消息，[要做什么](xju_elevator/doc/elevator_link_node.md#接真的电梯)。没有接口就等装上机械臂，[要做什么](xju_simu/doc/button_arm_node.md#换成真的机械臂)
4. 接上喇叭，有人陪着走完整的流程，听听声音够不够大、说法合不合适，[怎么改](xju_elevator/doc/voice_node.md#改说法)

### 来源和许可
本仓库使用 GPL-3.0，和 xju-robot 相同，见 [LICENSE](LICENSE)。用到的其他代码保留各自的许可：

| 内容 | 来源 | 许可 |
| --- | --- | --- |
| 场景、车型、地图、任务状态机、感知等 | [xju-robot](https://github.com/TriumphK/xju-robot)，原作者 Mr.Tony | GPL-3.0 |
| `amcl3d` | [amcl3d](https://github.com/fada-catec/amcl3d)，FADA-CATEC | Apache-2.0 |
| `KeepOutLayer` | 原作者修改的 [navigation](https://github.com/ros-planning/navigation) | BSD |
| `ackermann_teleop.py` | MuSHR | BSD 3-Clause |
| `xju_perception` 的 UKF | Autoware `imm_ukf_pda_track` | Apache-2.0 |
| `coverage_path_planner` 的 `bezier.hpp` | 见文件开头 | MIT |
| 播报的录音 `xju_elevator/voice` | 用 [Kokoro v1.1](https://huggingface.co/hexgrad/Kokoro-82M-v1.1-zh) 语音模型合成 | 模型是 Apache-2.0 |
| 二维码图片 `tag36h11_*.png` | [AprilTag](https://github.com/AprilRobotics/apriltag) 的 36h11 码 | BSD 2-Clause |
| 房间模型 `Indoor20x20` | sy.chen，随 xju-robot 一起发布 | 作者没有单独说明 |
