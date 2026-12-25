## wall_follow_node
沿墙走：车身侧面和墙保持固定距离，前面碰到墙就原地转弯。只用一个二维激光，不需要地图和定位。

### 运行

```bash
# 终端 1，把车放在墙边，墙在车的右侧
ros2 launch xju_simu simple_world_launch.py y_pos:=-3.0
# 终端 2，默认墙在右边
ros2 run xju_pnc wall_follow_node --ros-args -p use_sim_time:=true
# 墙在左边
ros2 run xju_pnc wall_follow_node --ros-args -p use_sim_time:=true -p direction:=left
```

按 Ctrl-C 退出，退出前会停车。

### 话题

| 话题 | 类型 | 方向 |
| --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan` | 订阅 |
| `/cmd_vel` | `geometry_msgs/Twist` | 发布，10 Hz |
| `/wf_marker` | `visualization_msgs/Marker` | 发布，红点是前方最近的障碍，蓝点是侧面最近的墙 |

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `base_frame` | `base_link` | 车体坐标系 |
| `front_length` | `0.3` | `base_link` 到车头的距离，m |
| `half_width` | `0.2` | 车宽的一半，m |
| `margin` | `0.05` | 判断正前方时两边多留的宽度，m |
| `side_target` | `0.1` | 侧面和墙保持多远，m |
| `max_vel_x` | `0.8` | 最大线速度，m/s |
| `max_vel_theta` | `0.5` | 最大角速度，rad/s |
| `direction` | `right` | 墙在哪一边，`right` 或 `left` |

### 正常现象
终端每秒打印一行状态：`meet` 是前面快碰到墙，`bye` 是侧面的墙没了，正在慢慢转过去找。`front` 或 `wall` 是 `inf` 表示那个方向没有扫到东西。

按上面的命令启动，车会先沿着下面的墙往右开，再从右下角的开口出去，绕着房子外墙走。

### 注意
- 导航时不要运行它，两边会抢 `/cmd_vel`
- 开始时车身侧面要在墙的 0.3 m 以内。离得远了它会朝墙的那一侧原地转小圈，走不到墙边

### 对应原工程
`pnc/node/wall_follow_node.cpp`。原来没有收到激光时也会往前开，激光的安装位置固定写在代码里，现在没有激光就停车，安装位置从 TF 读。
