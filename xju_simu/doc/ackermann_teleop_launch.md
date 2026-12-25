## ackermann_teleop_launch.py / ackermann_teleop.py
窗口键盘遥控，阿克曼小车和三轮车共用。`ackermann_launch.py`、`tricycle_launch.py` 默认已经打开它。

### 运行

```bash
ros2 launch xju_simu ackermann_teleop_launch.py
```

或者直接运行脚本，自己指定速度：

```bash
ros2 run xju_simu ackermann_teleop.py --ros-args -p speed:=0.5 -p max_steering_angle:=0.3
```

点一下弹出的窗口让它获得焦点：

| 按键 | 动作 |
| --- | --- |
| `W` / `S` | 按住前进 / 后退 |
| `A` / `D` | 按住左转 / 右转 |
| `Q` | 退出 |

### 参数
launch 从 `config/ackermann_teleop.yaml` 读取：

| 参数 | launch 里的值 | 脚本默认值 | 说明 |
| --- | --- | --- | --- |
| `speed` | `1.0` | `2.0` | 行驶速度，m/s |
| `max_steering_angle` | `0.34` | `0.6` | 前轮转角，rad |

### 话题
发布 `/ackermann_cmd_mux/output`（`ackermann_msgs/AckermannDriveStamped`），只在按着键时发，松开后补发一次 0。所以不按键时不会和导航抢控制。

### 常见问题
- **`No module named 'tkinter'`**：`sudo apt install python3-tk`
- **按键没反应**：窗口没有焦点，或者输入法处于中文状态
- 需要图形界面，纯 SSH 登录时用不了，可以改用 [teleop_key](teleop_key.md)，它发的 `cmd_vel` 会被 `twist_to_ackermann` 转换

### 对应原工程
`simu/launch/ackermann_teleop.launch`、`simu/teleop/ackermann_teleop.py`，源自 MuSHR 项目，BSD 3-Clause 许可。
