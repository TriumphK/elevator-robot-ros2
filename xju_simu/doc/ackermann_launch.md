## ackermann_launch.py
简单室内场景加阿克曼小车（后轮驱动、前轮转向），同时加载控制器、打开键盘遥控窗口。

### 运行

```bash
ros2 launch xju_simu ackermann_launch.py
# 不开遥控窗口，例如准备用导航控制
ros2 launch xju_simu ackermann_launch.py teleop:=false
```

点一下遥控窗口让它获得焦点，按住 `W` `A` `S` `D` 行驶，松开停车，`Q` 退出。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `x_pos` | `0.0` | 小车初始位置，单位 m |
| `y_pos` | `0.0` | 同上 |
| `z_pos` | `0.07` | 轮子半径是 0.07 m，这个高度刚好着地 |
| `gui` | `true` | `false` 时不开 Gazebo 界面 |
| `teleop` | `true` | 是否打开键盘遥控窗口 |

### 指令怎么传到轮子

```
/cmd_vel ──> twist_to_ackermann ──┐
                                  ├─> /ackermann_cmd_mux/output ──> servo_commands ──> 两个控制器 ──> Gazebo
遥控窗口 ─────────────────────────┘
```

分别见 [twist_to_ackermann](twist_to_ackermann.md)、[servo_commands](servo_commands.md)、[ackermann_control_launch.py](ackermann_control_launch.md)。

### 正常现象
终端里依次出现三个控制器加载成功的提示，也可以自己查：

```bash
ros2 control list_controllers
# joint_state_broadcaster、wheel_velocity_controller、steering_position_controller 都是 active
```

### 常见问题
- **`spawner` 一直等 `/controller_manager`**：控制器管理器由 Gazebo 里的 `gz_ros2_control` 插件启动，要等小车放进场景以后才有。一直没有的话检查是否装了 `ros-jazzy-gz-ros2-control`。
- **小车只转轮子不走**：阿克曼小车不能原地转向，要同时按 `W` 或 `S`。

### 对应原工程
`simu/launch/ackermann.launch`。配套的导航是 [nav2_ackermann_launch.py](../../xju_pnc/doc/nav2_ackermann_launch.md)，导航时启动仿真要加 `teleop:=false`。
