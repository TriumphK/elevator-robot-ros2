## elevator_link_node
和电梯通信：把机器人的要求（来哪一层、按不按住门）发给电梯，把电梯报告的楼层和门整理好发给别的节点。通信断了马上告诉它们，改用别的办法。

### 运行
[elevator_launch.py](elevator_launch.md) 已经启动它。单独运行要带上配置：

```bash
ros2 run xju_elevator elevator_link_node --ros-args -p use_sim_time:=true \
  --params-file $(ros2 pkg prefix --share xju_elevator)/config/elevator.yaml
```

看通信好不好、电梯在几楼：

```bash
ros2 topic echo /elevator/car_state
```

### 用什么消息
用 [Open-RMF](https://github.com/open-rmf/rmf_internal_msgs) 的电梯消息 `rmf_lift_msgs`，它是机器人和电梯对接的一套开源接口，不用自己再定义：

| 话题 | 方向 | 内容 |
| --- | --- | --- |
| `/lift_requests` | 机器人发给电梯 | `LiftRequest`：去哪一层，按不按住门 |
| `/lift_states` | 电梯发给机器人 | `LiftState`：在哪一层、门、动不动、归谁用 |

- 只多登记一个自己的楼层，不取消别人按的，也不独占电梯（`REQUEST_HUMAN_MODE`）
- 要用电梯时，每秒重发一次请求；不用了就发 `REQUEST_END_SESSION`，一直发到电梯把它放开

### 怎么算断了
断了以后 `/elevator/car_state` 的 `connected` 变成 `false`，`detail` 是原因。恢复 1 s 以后重新使用。

- 2 s 没有收到状态
- 一直收到，但是里面的 `lift_time` 不往前走了，就是电梯那边的程序卡住了
- 电梯在消防、紧急、离线模式

### 接真的电梯
仿真里电梯那一侧是 [elevator_server_node](../../xju_simu/doc/elevator_server_node.md)。真的电梯要写一个小程序代替它：一头接厂家的接口或者梯控，一头收发上面两个话题。

1. `LiftState` 每秒至少发一次，`lift_time` 填当时的时间，`lift_name` 和配置里的 `lift_name` 一致
2. `current_floor` 填电梯显示的楼层名。和机器人用的不一样，就在 `elevator.yaml` 那一层下面写 `lift_floor`，比如 `lift_floor: "1"`
3. 收到 `LiftRequest`：`request_type` 是 `REQUEST_END_SESSION` 就放开门，忘掉这个机器人；否则登记 `destination_floor`，接受了就把它写进 `LiftState` 的 `destination_floor`，把 `session_id` 也写进去
4. `door_state` 是 `DOOR_OPEN`，到了以后一直按住开门键；是 `DOOR_CLOSED` 就不管，让门按正常的时间关，不要当成按关门键：机器人的车身刚进轿厢就会这样发，它还在里面停车
5. 好几秒没有收到请求，就当机器人掉线了，放开门，不影响别人用

电梯的接口要找物业和电梯厂家开通。没有接口时，可以给机器人装机械臂，或者请人代按，见 [操作电梯的办法](elevator_launch.md#操作电梯的办法)。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `lift_name` | `lift` | 用哪一部电梯，别的电梯的状态不理会 |
| `session_id` | `xju` | 机器人的名字，几台机器人用同一部电梯时要不一样 |
| `floors` | 无 | 楼层名，从低到高 |
| `<楼层名>.lift_floor` | 和楼层名一样 | 电梯那边怎么叫这一层 |
| `link_timeout` | 2.0 | 多久没有新的状态算断了 s |
| `link_recover_time` | 1.0 | 恢复以后稳定多久才重新使用 s |
| `link_resend_period` | 1.0 | 隔多久重发一次请求 s |

### 话题
- 订阅 `/lift_states`、`/elevator/command`（`xju_interfaces/ElevatorCommand`，乘梯流程发的）
- 发布 `/lift_requests`、`/elevator/car_state`（`xju_interfaces/ElevatorCar`）
