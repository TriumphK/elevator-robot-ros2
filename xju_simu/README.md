## xju_simu
仿真功能包：Gazebo Harmonic 场景（包括带电梯的五层楼）、三种车型（差速、阿克曼、三轮）和遥控工具。

### launch

| 文件 | 作用 | 说明 |
| --- | --- | --- |
| `simple_world_launch.py` | 简单室内场景 + 差速小车，建图定位导航都先在这里跑 | [说明](doc/simple_world_launch.md) |
| `apartment_launch.py` | 公寓场景 + 差速小车 | [说明](doc/apartment_launch.md) |
| `bigscene_launch.py` | 大场景 + 差速小车 | [说明](doc/bigscene_launch.md) |
| `traffic_world_launch.py` | 带单行道的厂房 + 差速小车，跑半结构化道路用 | [说明](doc/traffic_world_launch.md) |
| `vslam_world_launch.py` | 墙上贴满画的房间 + 差速小车，跑视觉 SLAM 用 | [说明](doc/vslam_world_launch.md) |
| `elevator_world_launch.py` | 五层楼 + 电梯 + 乘客 + 差速小车，跑乘电梯用 | [说明](doc/elevator_world_launch.md) |
| `ackermann_launch.py` | 简单室内场景 + 阿克曼小车 + 控制器 + 遥控窗口 | [说明](doc/ackermann_launch.md) |
| `tricycle_launch.py` | 简单室内场景 + 三轮车 + 控制器 + 遥控窗口 | [说明](doc/tricycle_launch.md) |
| `gz_world_launch.py` | 上面几个共用的部分，也可以自己指定场景和车型 | [说明](doc/gz_world_launch.md) |
| `ackermann_control_launch.py` | 只加载阿克曼小车的控制器 | [说明](doc/ackermann_control_launch.md) |
| `tricycle_control_launch.py` | 只加载三轮车的控制器 | [说明](doc/tricycle_control_launch.md) |
| `ackermann_teleop_launch.py` | 只打开键盘遥控窗口 | [说明](doc/ackermann_teleop_launch.md) |

### 可执行程序

| 程序 | 作用 | 说明 |
| --- | --- | --- |
| `teleop_key` | 终端键盘遥控差速小车 | [说明](doc/teleop_key.md) |
| `xju_bridge_node` | 指令与反馈对比，同时给 `amcl3d` 提供里程计 | [说明](doc/xju_bridge_node.md) |
| `twist_to_ackermann` | `cmd_vel` 转 `AckermannDriveStamped` | [说明](doc/twist_to_ackermann.md) |
| `servo_commands` | `AckermannDriveStamped` 转成各个轮子的指令 | [说明](doc/servo_commands.md) |
| `ackermann_teleop.py` | 窗口键盘遥控阿克曼、三轮车 | [说明](doc/ackermann_teleop_launch.md) |
| `classic_world_to_gz.py` | 把 Gazebo Classic 的场景转成 Harmonic 的 | [说明](doc/classic_world_to_gz.md) |
| `sensor_fault_node` | 让某个传感器、和电梯的通信出故障，测试备用方案用 | [说明](doc/sensor_fault_node.md) |
| `battery_sim_node` | 仿真的电池：走路耗电，停在充电桩旁边就充电 | [说明](doc/battery_sim_node.md) |
| `elevator_server_node` | 电梯那一侧的通信接口 | [说明](doc/elevator_server_node.md) |
| `button_arm_node` | 代替机械臂按电梯的按钮 | [说明](doc/button_arm_node.md) |
| `elevator_passenger_node` | 会进出电梯的乘客，有十几种场面 | [说明](doc/elevator_passenger_node.md) |
| `elevator_attendant_node` | 替机器人按电梯的调度员，默认不用 | [说明](doc/elevator_attendant_node.md) |
| `make_elevator_world.py` | 生成带电梯的多层楼场景和地图 | [说明](doc/make_elevator_world.md) |

### 目录

| 目录 | 内容 |
| --- | --- |
| `worlds/` | 6 个场景。`elevator.sdf` 由 `make_elevator_world.py` 生成，其他由原来的 `.world` 转换得到 |
| `models/`、`media/` | 自建模型和贴图 |
| `urdf/` | 三种车型。`xju_macros.xacro` 是公用的轮子、雷达、IMU |
| `config/` | 话题桥接配置和控制器配置 |
| `rviz/xju.rviz` | 看传感器数据用 |

### 编译

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to xju_simu
source install/setup.bash
```
