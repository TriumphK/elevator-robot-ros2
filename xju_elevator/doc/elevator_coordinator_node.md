## elevator_coordinator_node
乘梯流程，提供动作 `/go_to_floor`：去某一层的某个位置，不在同一层就乘电梯。叫电梯、选楼层、按住门都由机器人自己做。

### 运行
[elevator_launch.py](elevator_launch.md) 已经启动它。单独运行要带上配置：

```bash
ros2 run xju_elevator elevator_coordinator_node --ros-args -p use_sim_time:=true \
  --params-file $(ros2 pkg prefix --share xju_elevator)/config/elevator.yaml \
  --params-file $(ros2 pkg prefix --share xju_elevator)/config/elevator_voice.yaml
```

### 动作 `/go_to_floor`

```bash
ros2 action send_goal --feedback /go_to_floor xju_interfaces/action/GoToFloor "{floor: F5, use_pose: true, pose: {x: 0.0, y: 0.0, yaw: 0.0}}"
```

| 字段 | 说明 |
| --- | --- |
| `floor` | 楼层名，和配置里的一致 |
| `use_pose` | `false` 时到了那一层、出了电梯就结束 |
| `pose` | 那一层地图里的位置，朝向单位 rad |

已经在这一层，就直接走过去。在轿厢里发目标也可以，会从选楼层开始，车头没有朝着门的话先掉头，不然看不到门。取消目标，机器人停在原地。

### 流程
反馈里的 `stage`，也发到 `/elevator/stage`：

| 阶段 | 在做什么 | 什么时候到下一步 |
| --- | --- | --- |
| `GO_WAITING` | 去候梯点。它在门的侧面，不挡别人出来。站着人就换一个 | 到了 |
| `WAIT_CALL` | 叫电梯，等它来 | 门开了 |
| `YIELD_ENTER` | 按住门，让里面的人先出来，再看哪里有位置 | 没有人在动，有位置。连着让过几趟以后，里面的人出来了就进 |
| `LOOK` | 从候梯点看不全，到门前面看一眼。让过一趟以后，看到的位置能用就不看了 | 看过了 |
| `ENTERING` | 进轿厢，停到空着的位置，掉头朝着门。[倒着进](#倒着进) 的话不用掉头 | 到了。位置被占了就换一个，被挡住就退回去重来 |
| `WAIT_FLOOR` | 选目标楼层，放开门 | 电梯动了 |
| `RIDING` | 电梯在动。还没有朝着门的话，走稳以后转过来；到站以后没有人按住门的话，再往门口挪一点 | 停稳了。不是目标楼层就回到 `WAIT_FLOOR`，留在里面 |
| `IDENTIFY` | 停了，但是不确定是几楼，按住门看标签和激光 | 楼层管理判断出来了 |
| `WAIT_DOOR` | 到了，等门开 | 门开了 |
| `YIELD_EXIT` | 按住门，让人先走 | 没有人在动，路也通。后面的人被自己挡住了，就自己先走 |
| `EXITING` | 出电梯，走到出梯点 | 到了 |
| `GO_GOAL` | 去目标位置 | 到了，动作结束 |

下面几个阶段遇到了才有：

| 阶段 | 在做什么 |
| --- | --- |
| `STEP_OUT` | 停靠时挡着要出去的人，先出来让他；进来以后没法选楼层，出来等；或者往里走到门口进不去了，按住门退出来 |
| `LET_GO` | 里面满了，或者一直出不去，放电梯走，过一会儿再来 |
| `GO_PANEL`、`PRESS` | 用机械臂时，走到按钮面板前面，按按钮 |
| `PAUSED` | 传感器坏到不能走了，停在原地求助。恢复了按当时的情况接着走 |

### 倒着进
`enter_backward` 设成 `true`（配置里默认就是）：等电梯的时候就转过身，背对着门；门开了倒着进去，停下时正好朝着门，不用在轿厢里掉头，出来时直接往前走。中途出来让人也一样，往前走出来，等他走了再倒回去。

- **要看得到身后**：背面装一个深度相机，或者有三维激光，有一样就行。[sensor_guard_node](sensor_guard_node.md#看身后) 把后相机切成一层发到 `/scan_back`，这时看门、看人、找空位置都用它和 `/scan_around`
- **看不到身后就正着进**：两样都没有数据，过 2 s 就转过来朝着门，和原来一样；正在往里倒的时候看不到了，先停下、出来，再转过来进
- **停在哪里**：不用在里面掉头，只要放得下车身就能停，比正着进多一些位置可以选。车身多大写在配置的 `body_center`、`body_radius` 里
- **什么时候叫电梯**：电梯在别的楼层，走到候梯点就先叫，一边转身一边等它来；就在这一层，转好了再叫，免得门开着等
- **倒车用另一个控制器**：每次导航前往话题 `/controller_selector` 发名字，[行为树](../../xju_pnc/doc/navigation_launch.md) 按它换。倒着进用 `backward_controller`，别的时候用 `forward_controller`
- 用机械臂时，按完呼梯键在门前面等的那一会儿转过身；门马上就开的话，正对着面板，就直接正着进去

### 怎么操作电梯
按 `controls` 的顺序，用第一个现在能用的办法，中途随时会换：

- **`link` 通信**：把要求发到 `/elevator/command`，由 [elevator_link_node](elevator_link_node.md) 转给电梯。在厅外要电梯来这一层并按住门；进了轿厢改成目标楼层，放开门；到了再按住门，出去以后就不用了。一次最多按住 `hold_timeout` 秒
- **`arm` 机械臂**：走到面板前面，发动作 [/press_button](../../xju_simu/doc/button_arm_node.md)。没有人按住门，所以在门的正前方等，门一开就进去；有人要出来就马上退开；到站之前就转到朝着门，里面没有别人的话再往门口挪一点，门一开就出来。没赶上就再按一次。面板前面有人就等他走开
- **`person` 请人代按**：用语音请人叫电梯、按楼层、按开门键
- **都用不了**：还没进去就在外面等；已经选好楼层就接着坐，也提前挪到门口；进去了还没选上，趁门开着出来。关在里面 30 s 走不了，就请工作人员来看看

### 人优先
- 轿厢里和门口，除了墙和门以外的激光点都当作人。有人在走动就一直等；站着不动的，等 4 s，路通才走。进电梯时，别的候梯点还站着人也等 4 s，他们多半也在等这部电梯，只是还没有迈步
- 路不通只提示，不硬挤。门的正中间站着人，就看能不能从旁边过；直着走不通，就看拐一下行不行。车的两边平时各留 10 cm
- 有两种情况，两边各留 5 cm 就行：到站时请人让了 `squeeze_time` 秒还没有让开；已经在往里走了，不因为旁边的人挨着停车位、只差几厘米就退出来
- 出不去时，等 30 s 就放电梯走，跟着坐一程再回来，最多 5 趟
- 停在边上，不挡门口；去的位置离别人太近就换一个

**连着让几趟以后**：外面一直有人要进，一直让就一直坐不上。连着 `max_yields` 趟没有坐上，下一趟里面的人出来以后就进，不再等外面的人都进去。走得多近、多快仍然由 Nav2 和 [减速](sensor_guard_node.md#身边有人走动时减速) 管。设成 0 就是一直让。

**挡住了要下的人**：停在门附近的时候，下面两样看到一样就出去让，说“我挡住您了，我先出去，您先请。”，等他走了再进来：

1. 里面的人往门口走，停在半路。自己停在门的正前方时，谁出去都要绕着走，他一停住（`front_time` 秒）就让；停在旁边时等 `stuck_time` 秒，而且门中间没有别人在走，走得过去的不用让，过不来的多半推着车、坐着轮椅。人常常站在身后，前面的二维激光看不到，所以用三维激光切出来的一圈 `/scan_around`
2. 没有看到这样的人，但是门开着、没有人进出，一共 `open_timeout` 秒了电梯还不走，关了又开的也算：多半是有人在按开门键。一次停靠只这样让一次

自己也在这一层下的话，不用等别人先走，自己先出去就是让他。

### 对人说的话
发到 `/elevator/prompt`（`xju_interfaces/ElevatorPrompt`），由 [voice_node](voice_node.md) 念出来，也可以显示在屏幕上。以去五楼为例：

| 什么时候 | 说什么 | 配置里的名字 |
| --- | --- | --- |
| 开始往里走 | 我要进电梯了，去五楼，请注意。 | `entering` |
| 中途停靠，门口或者轿厢里有人 | 我去五楼，还没到，您先请。 | `going` |
| 过了前一层，下一站就到 | 快到五楼了，我要出电梯，麻烦让一让。 | `arriving` |
| 到了，门一开 | 五楼到了，我要出电梯了，请注意。 | `exiting` |
| 机械臂伸出来之前 | 我要按电梯了，请小心。<br>我要按五楼，请小心。 | `press_call`、`press_floor` |
| 有人在进出，自己等着 | 您先请。 | `go_first` |
| 里面没有位置了 | 您先走，我等下一趟。 | `wait_next` |
| 里面的人要下，自己正好挡着 | 我挡住您了，我先出去，您先请。 | `step_out` |
| 进来以后没法选楼层，趁门开着出去 | 我选不了楼层，先出去等，请注意。 | `get_off` |
| 到了，但是路被挡住 | 不好意思，我要出电梯，麻烦让一下。 | `make_way` |
| 要用机械臂，有人一直站在按钮前面 | 不好意思，我要按电梯，麻烦让一下。 | `ask_panel` |
| 等了 30 s 还是出不去，放电梯走 | 您先走，我等一下再出去。 | `stay_in` |
| 别人让开，自己出来了 | 谢谢您。 | `thanks` |
| 要叫工作人员：传感器坏了走不了，或者一直等不到电梯 | 我遇到问题了，请联系工作人员。 | `help` |
| 要叫工作人员：没有办法选楼层，被关在轿厢里 | 我出不去了，请联系工作人员。 | `help_cabin` |
| 要叫工作人员：停在门中间走不了 | 我挡住电梯门了，请帮忙把我推开，再联系工作人员。 | `help_door` |
| 叫过人以后又恢复了 | 我恢复正常了，要接着走了，谢谢。 | `recovered` |

- 每一句怎么说都写在 [config/elevator_voice.yaml](../config/elevator_voice.yaml) 里，不用改代码，改完重新录音，见 [voice_node](voice_node.md#改说法)
- 说的楼层是要去的楼层。没有选上楼层时不说“快到了”，因为电梯不一定会停
- `going`、`arriving` 每次停靠只说一遍；`exiting` 门一开就说，等了 8 s 以上才轮到自己走的话，走之前再说一遍；其他的话 8 s 重复一次
- `detail` 只在求助时有，写着哪些传感器坏了、通信断没断，给工作人员看，不念出来
- `type` 给程序用，比如决定哪一句更要紧

用 `person`，也就是请人代按时，还会说下面这些：

| 什么时候 | 说什么 | 配置里的名字 |
| --- | --- | --- |
| 等电梯 | 您好，我要去五楼，请帮我按一下电梯，谢谢。 | `call` |
| 进来以后 | 请帮我按一下五楼，谢谢。 | `select_floor` |
| 到了门没有开 | 请帮我按一下开门键，谢谢。 | `open_door` |
| 判断不出是几楼 | 请问现在是几楼？请告诉我，再帮我按住开门键，谢谢。 | `tell_floor` |
| 进、出、中途停靠、出来以后 | 我要进电梯了，去五楼，请帮我挡一下门。<br>五楼到了，我要出电梯了，请帮我挡一下门。<br>我还没到，我要去五楼。<br>我出来了，谢谢您。 | `entering_person`、`exiting_person`、`going_person`、`thanks_person` |

看它说了什么：

```bash
ros2 topic echo /elevator/prompt --field text
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `global_frame` | `map` | 地图坐标系 |
| `base_frame` | `base_link` | 车体坐标系 |
| `odom_frame` | `odom` | 里程计坐标系，停着看人的时候，用它判断自己动没动 |
| `controls` | `[link, arm]` | 操作电梯的办法，排在前面的先用 |
| `park_spots` | 见配置，12 个 | 轿厢里可以停的位置 `[x1, y1, x2, y2, ...]`，电梯坐标系，从前往后找第一个空着的。平时只用前几个，后面的是人多时用的 |
| `cabin_panel_pose` | `[0.15, -0.32, -1.5708]` | 用机械臂按轿厢里的按钮时停在哪里，电梯坐标系 |
| `person_margin` | 0.3 | 候梯时离别人至少多远 m |
| `yield_time` | 1.5 | 周围没有人时，等多久就可以走 s |
| `person_delay` | 4.0 | 有人但是站着不动，等多久 s |
| `hold_timeout` | 30.0 | 一次最多按住门多久 s。进电梯时退出来重来也接着算，到了就放电梯走；正往里走、往外退的那一步不打断 |
| `max_yields` | 2 | 连着让几趟以后就按先来后到，0 是一直让 |
| `stuck_time` | 2.0 | 里面的人往门口走，停在半路多久，就出去让他 s |
| `front_time` | 0.3 | 自己停在门的正前方时，用这个代替 `stuck_time` s |
| `open_timeout` | 10.0 | 门开着、没有人进出，电梯多久不走就出去让一下 s。要比电梯自己关门的时间长，不然每一站都会白出去 |
| `squeeze_time` | 5.0 | 到站时出不去，请人让了多久还没有让开，就两边只留一半的余量，慢慢出去 s |
| `enter_backward` | false（配置里是 true） | 等电梯时转过身，倒着进轿厢 |
| `forward_controller` | `FollowPath` | 倒着进打开时，平时用哪个控制器 |
| `backward_controller` | `BackIn` | 倒着进时用哪个控制器，在 `config/elevator_nav.yaml` 里 |
| `let_go_time` | 6.0 | 放电梯走以后，门关上多久再叫 s。每多一次就多等一些 |
| `ask_open_time` | 6.0 | 用机械臂或者请人代按时，到站以后门多久没开就再按一次 s |
| `prompt_period` | 8.0 | 同一句话隔多久重复 s |
| `prompts.*` | 见 `elevator_voice.yaml` | 每一句的说法 |
| `call_timeout` | 900.0 | 一直等不到电梯，多久以后放弃 s |
| `ride_timeout` | 300.0 | 在轿厢里电梯一直不动，也出不去，多久以后放弃 s |
| `help_timeout` | 600.0 | 求助以后多久没有恢复就放弃 s |
| `max_retries` | 3 | 去候梯点、去面板、进电梯、出电梯，各允许失败几次。进电梯时被人挡住不算失败 |
| `move_timeout` | 90.0 | 进出电梯、去候梯点，每次最多走多久 s |
| `goal_timeout` | 300.0 | 去目标位置最多走多久 s |
| `goal_retries` | 3 | 去目标位置允许失败几次 |

楼层表、电梯尺寸、候梯点的参数见 [config/elevator.yaml](../config/elevator.yaml) 里的注释。

### 话题
- 订阅 `/scan`、`/scan_around`、`/scan_back`（倒着进时）、`/sensor_health`、`/elevator/ride_state`、`/elevator/floor_state`、`/elevator/car_state`、TF
- 发布 `/elevator/stage`、`/elevator/prompt`、`/elevator/command`、`/elevator/door`（激光看到的门：`open`、`closed`，3 s 没有看清就是 `unknown`）、`/elevator/markers`（RViz 里的轿厢、候梯点和现在的阶段）
- `enter_backward` 打开时还发布 `/look_back`（`std_msgs/Bool`，要不要打开后相机）、`/controller_selector`（`std_msgs/String`，用哪个控制器）
- 用 Nav2 的动作 `/navigate_to_pose` 走路，用动作 `/press_button` 按按钮
