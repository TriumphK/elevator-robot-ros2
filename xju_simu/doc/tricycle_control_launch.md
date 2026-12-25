## tricycle_control_launch.py
加载三轮车的控制器，并启动指令转换节点。[tricycle_launch.py](tricycle_launch.md) 已经包含它，只有自己用 `gz_world_launch.py` 组合场景时才需要单独运行。

### 运行前
Gazebo 里已经有三轮车。

### 运行

```bash
ros2 launch xju_simu tricycle_control_launch.py
```

没有可调的参数。

### 启动的内容
1. `joint_state_broadcaster`：发布 `/joint_states`
2. 上一个加载完以后，再加载两个指令控制器：

| 控制器 | 关节 | 指令话题 | 内容 |
| --- | --- | --- | --- |
| `wheel_velocity_controller` | `front_wheel_joint` | `/wheel_velocity_controller/commands` | 前轮转速，rad/s |
| `steering_position_controller` | `front_steering_hinge_joint` | `/steering_position_controller/commands` | 前轮转角，rad |

3. [twist_to_ackermann](twist_to_ackermann.md) 和 [servo_commands](servo_commands.md)

控制器的配置在 `config/tricycle_control.yaml`，由车型文件里的 `gz_ros2_control` 插件读取，更新频率 100 Hz。

### 单独试控制器

```bash
ros2 topic pub -r 10 /wheel_velocity_controller/commands std_msgs/msg/Float64MultiArray "{data: [5.0]}"
ros2 topic pub -r 10 /steering_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.2]}"
```

### 对应原工程
`simu/launch/tricycle_control.launch`。原来每个轮子一个 `ros_control` 控制器、一个话题，现在按“速度”和“转角”合成两个。
