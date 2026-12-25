## teleop_key
终端键盘遥控。差速小车直接能用；阿克曼、三轮车的 `twist_to_ackermann` 在运行时也能用。

### 运行

```bash
ros2 run xju_simu teleop_key
# 限制最大速度
ros2 run xju_simu teleop_key --ros-args -p max_linear:=0.5
```

| 按键 | 动作 |
| --- | --- |
| `w` / `x` | 线速度加 / 减一档 |
| `a` / `d` | 角速度加 / 减一档 |
| `s` 或空格 | 停车 |
| `Ctrl-C` | 退出，退出前会发一次停车 |

按一下速度就一直保持，不用按住。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `max_linear` | `1.0` | 最大线速度，m/s |
| `max_angular` | `0.5` | 最大角速度，rad/s |
| `linear_step` | `0.1` | 每按一次线速度变化多少 |
| `angular_step` | `0.1` | 每按一次角速度变化多少 |

### 话题
以 10 Hz 发布 `/cmd_vel`（`geometry_msgs/Twist`）。

### 常见问题
- **提示 `stdin is not a terminal`**：要在终端里用 `ros2 run` 运行，不能写进 launch 文件
- **导航时小车一顿一顿**：它停着不动时也在发 0 速度，会和导航抢 `/cmd_vel`，导航前先退出

### 对应原工程
`simu/teleop/teleop_key`，原来是 Python 脚本，现在用 C++ 重写
