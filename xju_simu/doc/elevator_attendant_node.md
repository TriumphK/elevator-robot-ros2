## elevator_attendant_node
仿真里的“电梯调度员”：听到机器人的提示，过两秒替它按电梯。机器人平时自己操作电梯，默认不启动它；电梯没有接口、机器人也没有机械臂时，才需要这样一个人。

### 运行

```bash
# 终端 1
ros2 launch xju_simu elevator_world_launch.py attendant:=true
# 终端 2：复制一份配置，把 controls 改成 ["person"]
cp $(ros2 pkg prefix --share xju_elevator)/config/elevator.yaml ~/person.yaml
ros2 launch xju_elevator elevator_launch.py params_file:=$HOME/person.yaml
```

单独运行：

```bash
ros2 run xju_simu elevator_attendant_node --ros-args -p use_sim_time:=true
```

想自己当调度员，就不启动它，用命令按电梯，见 [elevator_world_launch.py](elevator_world_launch.md#自己按电梯)。

### 做什么

| 机器人说 | 他做的事 |
| --- | --- |
| 请帮我叫电梯 | 把电梯叫到机器人所在的楼层 |
| 请帮我按几楼 | 按那一层 |
| 请帮我按开门键 | 按开门键 |
| 我要进电梯了、我要出电梯了、我先出去、您先请、麻烦让一下 | 一直按住开门键 |
| 我不确定现在是几楼 | 按住开门键，告诉它，调用服务 `/elevator/set_floor` |

他看得见电梯和机器人的真实位置，但是不会主动告诉机器人，只有机器人问了才说。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `floors` | `[F1, F2, F3, F4, F5]` | 楼层名，从低到高 |
| `reaction_time` | 2.0 | 听到以后多久动手 s |
| `cabin_center` | `[8.0, 0.0]` | 轿厢中心，世界坐标 |
| `cabin_size` | 1.6 | 轿厢边长 m |
| `answer_floor` | `true` | 机器人问现在是几楼时，回不回答 |

### 话题
- 订阅 `/elevator/prompt`、`/elevator_sim/state`、`/sim/odom`
- 发布 `/elevator_sim/press`、`/elevator_sim/open_door`
- 调用服务 `/elevator/set_floor`
