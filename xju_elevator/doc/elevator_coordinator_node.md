## elevator_coordinator_node
乘梯流程，提供动作 `/go_to_floor`：去某一层的某个位置，不在同一层就乘电梯。

### 运行
[elevator_launch.py](elevator_launch.md) 已经启动它。单独运行要带上配置：

```bash
ros2 run xju_elevator elevator_coordinator_node --ros-args -p use_sim_time:=true \
  --params-file $(ros2 pkg prefix --share xju_elevator)/config/elevator.yaml
```

### 动作 `/go_to_floor`

```bash
ros2 action send_goal --feedback /go_to_floor xju_interfaces/action/GoToFloor "{floor: F3, use_pose: true, pose: {x: 0.0, y: 0.0, yaw: 0.0}}"
```

| 字段 | 说明 |
| --- | --- |
| `floor` | 楼层名，和配置里的一致 |
| `use_pose` | `false` 时到了那一层、出了电梯就结束 |
| `pose` | 那一层地图里的位置，朝向单位 rad |

已经在这一层，就直接走过去。在轿厢里发目标也可以，会从“请人按楼层”开始，车头没有朝着门的话先掉头，不然看不到门。取消目标，机器人停在原地。

### 流程
反馈里的 `stage`，也发到 `/elevator/stage`：

| 阶段 | 在做什么 | 什么时候到下一步 |
| --- | --- | --- |
| `GO_WAITING` | 去候梯点。它在门的侧面，不挡别人出来 | 到了 |
| `WAIT_CALL` | 请人叫电梯，每 8 s 说一次 | 门开了 |
| `YIELD_ENTER` | 让里面的人先出来 | 没有人在动，路也通 |
| `ENTERING` | 进轿厢，掉头朝着门 | 到了。被挡住就退回候梯点重来 |
| `WAIT_FLOOR` | 请人按楼层 | 电梯动了 |
| `RIDING` | 电梯在动 | 停稳了。不是目标楼层就回到 `WAIT_FLOOR`，留在里面 |
| `IDENTIFY` | 停了，但是不确定是几楼 | 楼层管理判断出来了，或者人告诉它了 |
| `WAIT_DOOR` | 到了，等门开。6 s 还没开就请人按开门键 | 门开了 |
| `YIELD_EXIT` | 让人先走 | 没有人在动，路也通 |
| `EXITING` | 出电梯，走到出梯点 | 到了 |
| `GO_GOAL` | 去目标位置 | 到了，动作结束 |
| `PAUSED` | 传感器坏到不能走了，停在原地求助 | 恢复了，按当时的情况接着走 |

### 人优先
- 轿厢里和门口，除了墙以外的激光点都当作人。有人在走动就一直等；站着不动的，等 4 s，路通才走
- 路不通只提示，不硬挤：进不去说“麻烦给我留个位置”，出不来说“麻烦让一下”
- 说“我要进电梯了”“我要出电梯了”时请人挡一下门

### 对人说的话
发到 `/elevator/prompt`（`xju_interfaces/ElevatorPrompt`）。`text` 接语音播报或者屏幕，`type` 给程序用。同一句 8 s 重复一次。

```bash
ros2 topic echo /elevator/prompt --field text
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `global_frame` | `map` | 地图坐标系 |
| `base_frame` | `base_link` | 车体坐标系 |
| `inside_margin` | 0.25 | 离轿厢壁多远才算在轿厢里 m |
| `park_pose` | `[-0.15, 0.0, 0.0]` | 在轿厢里停在哪里，电梯坐标系 |
| `yield_time` | 1.5 | 周围没有人时，等多久就可以走 s |
| `person_delay` | 4.0 | 有人但是站着不动，等多久 s |
| `ask_open_time` | 6.0 | 到站以后门多久没开，就请人按开门键 s |
| `prompt_period` | 8.0 | 同一句话隔多久重复 s |
| `call_timeout` | 900.0 | 一直等不到电梯，多久以后放弃 s |
| `ride_timeout` | 300.0 | 在轿厢里电梯一直不动，多久以后放弃 s |
| `help_timeout` | 600.0 | 求助以后多久没有恢复就放弃 s |
| `max_retries` | 3 | 去候梯点、进电梯、出电梯，各允许失败几次 |
| `move_timeout` | 90.0 | 进出电梯、去候梯点，每次最多走多久 s |
| `goal_timeout` | 300.0 | 去目标位置最多走多久 s |
| `goal_retries` | 3 | 去目标位置允许失败几次 |

楼层表、电梯尺寸、候梯点的参数见 [config/elevator.yaml](../config/elevator.yaml) 里的注释。

### 话题
- 订阅 `/scan`、`/sensor_health`、`/elevator/ride_state`、`/elevator/floor_state`、TF
- 发布 `/elevator/stage`、`/elevator/prompt`、`/elevator/door`（`open`、`closed`、`unknown`）、`/elevator/markers`（RViz 里的轿厢、候梯点和现在的阶段）
- 用 Nav2 的动作 `/navigate_to_pose` 走路
