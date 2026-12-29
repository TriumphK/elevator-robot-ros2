## xju_interfaces
其他功能包共用的消息、服务和动作。这个包没有可执行程序，也没有 launch，编译好、`source` 之后就能用。

```bash
colcon build --packages-select xju_interfaces
source install/setup.bash
# 查看定义
ros2 interface show xju_interfaces/srv/XjuTask
```

### 消息

| 消息 | 用途 | 谁在用 |
| --- | --- | --- |
| `msg/FusionAnalysis` | 速度指令和反馈放在一条消息里，画曲线用 | `xju_simu` 的 `xju_bridge_node` 发布 |
| `msg/XjuPose` | 平面位姿 x、y、yaw | `FusionAnalysis` 的成员 |
| `msg/RangePose` | 测距锚点的一次测量 | `amcl3d` 订阅，没有测距设备时用不到 |
| `msg/SensorHealth` | 每个传感器好不好、现在用哪个测距传感器、限速多少 | `xju_elevator` 的 `sensor_guard_node` 发布 |
| `msg/RideState` | 电梯在不在动，上一趟升降了多少 | `ride_detector_node` 发布 |
| `msg/FloorState` | 在几楼、怎么判断的、在不在轿厢里 | `floor_manager_node` 发布 |
| `msg/ElevatorPrompt` | 机器人对人说的话 | `elevator_coordinator_node` 发布，`voice_node` 念出来 |
| `msg/ElevatorCommand` | 要电梯去哪一层、按不按住门 | `elevator_coordinator_node` 发布，`elevator_link_node` 转给电梯 |
| `msg/ElevatorCar` | 电梯自己报告的楼层和门，通信好不好 | `elevator_link_node` 发布 |
| `msg/SchedulerState` | 还没做完和最近做完的任务，每台机器人的电量、在做什么 | `xju_scheduler` 的 `task_scheduler_node`，或者 `xju_rl_scheduler` 的 `rl_scheduler_node` 发布 |
| `msg/ScheduledTask`、`msg/ScheduledRobot` | 一件任务、一台机器人 | `SchedulerState` 的成员 |

### 服务

| 服务 | 服务名 | 谁提供 |
| --- | --- | --- |
| `srv/XjuTask` | `/xju_task` | `xju_pnc` 的 `state_machine_node` |
| `srv/KeepOutZone` | `/xju_zone` | `xju_pnc` 的 `nav2_bridge_node`，它再转给两个代价地图里的 `keep_out_layer` |
| `srv/GetPathInZone` | `/xju_zone_path` | `coverage_path_planner` 的 `path_planning_node` |
| `srv/SetFloor` | `/elevator/set_floor` | `xju_elevator` 的 `floor_manager_node`，人告诉机器人现在是几楼 |
| `srv/SetFault` | `/set_fault` | `xju_simu` 的 `sensor_fault_node`，仿真里让传感器、通信出故障 |
| `srv/AddTask` | `/scheduler/add_task` | 调度节点，同上，提一件任务 |
| `srv/CancelTask` | `/scheduler/cancel_task` | 同上，取消还没有开始做的任务 |

### 动作

| 动作 | 动作名 | 谁提供 |
| --- | --- | --- |
| `action/GoToFloor` | `/go_to_floor` | `xju_elevator` 的 `elevator_coordinator_node`，去某一层的某个位置 |
| `action/PressButton` | `/press_button` | 机械臂的程序，按电梯的按钮。仿真里是 `xju_simu` 的 `button_arm_node` |

具体怎么调用见各功能包的说明：[任务状态机](../xju_pnc/doc/state_machine_node.md)、[禁行区](../xju_costmap_plugins/doc/keep_out_layer.md)、[覆盖路径](../coverage_path_planner/doc/path_planning_launch.md)、[乘电梯](../xju_elevator/doc/elevator_coordinator_node.md)、[按电梯按钮](../xju_simu/doc/button_arm_node.md)、[传感器故障](../xju_simu/doc/sensor_fault_node.md)、[调度](../xju_scheduler/doc/task_scheduler_node.md)。

### 和原工程的对应关系

| 原来 | 现在 |
| --- | --- |
| `simu/msg/fusion_analysis.msg`、`xjupose.msg` | `msg/FusionAnalysis.msg`、`msg/XjuPose.msg` |
| `rosinrange_msg/RangePose` | `msg/RangePose.msg` |
| `pnc/srv/xju_task.srv` | `srv/XjuTask.srv`，常量的数值不变，回复里多了 `success` |
| 作者修改的 `costmap_2d` 里的 `keepOutZone.srv` | `srv/KeepOutZone.srv`，`command` 的数值不变，多了膨胀方式 `option`、`success` 和 `message` |
| `coverage_path_planner/srv/GetPathInZone.srv` | `srv/GetPathInZone.srv`，回复里多了 `success` |
