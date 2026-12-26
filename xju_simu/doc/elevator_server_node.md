## elevator_server_node
仿真里电梯那一侧的通信接口，相当于真的电梯上厂家的接口或者梯控：收机器人的请求，替它登记楼层、按住门，并且报告电梯的状态。

### 运行
[elevator_world_launch.py](elevator_world_launch.md) 已经启动它。单独运行：

```bash
ros2 run xju_simu elevator_server_node --ros-args -p use_sim_time:=true
```

不用机器人，直接发一条请求试试。电梯会去三楼，并且一直按住门：

```bash
ros2 topic pub -r 1 /lift_requests rmf_lift_msgs/msg/LiftRequest \
  "{lift_name: lift, session_id: test, request_type: 2, destination_floor: F3, door_state: 2}"
# 另开一个终端看状态
ros2 topic echo /lift_states
```

停掉它，过 10 s 门就会关上。

### 做什么
- 登记机器人要去的楼层。乘客按过的不动，电梯和人一起用
- 到了那一层，机器人要按住门就一直按着；`REQUEST_END_SESSION` 或者 10 s 没有消息就放开
- 有别的机器人在用时，不理会后来的
- 电梯运行时报告离得最近的楼层，和真的电梯的楼层显示一样

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `lift_name` | `lift` | 电梯的名字 |
| `floors` | `[F1, F2, F3, F4, F5]` | 楼层名，从低到高 |
| `floor_heights` | `[0.0, 4.5, 8.1, 11.7, 15.3]` | 每层地面的高度 m |
| `session_timeout` | 10.0 | 机器人多久没有消息就放开门 s |

### 话题
- 订阅 `/sim/lift_requests`、`/elevator_sim/state`
- 发布 `/sim/lift_states`（每秒 5 次）、`/elevator_sim/press`、`/elevator_sim/open_door`

`/sim/` 下面的两个话题经过 [sensor_fault_node](sensor_fault_node.md) 变成 `/lift_requests`、`/lift_states`，所以可以模拟通信断了。消息的说明见 [elevator_link_node](../../xju_elevator/doc/elevator_link_node.md#用什么消息)。
