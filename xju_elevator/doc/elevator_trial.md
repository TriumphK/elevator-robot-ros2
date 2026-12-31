## elevator_trial.py
乘梯自动测试：在仿真里让机器人一趟一趟地坐电梯，每一趟安排不同的乘客，或者让不同的传感器、通信出故障，最后列一张表。只能在仿真里用。

### 运行

```bash
# 终端 1
ros2 launch xju_simu elevator_world_launch.py gui:=false scene:=empty
# 终端 2
ros2 launch xju_elevator elevator_launch.py
# 终端 3：先跑正常情况
ros2 run xju_elevator elevator_trial.py up down
# 再跑有人的、出故障的
ros2 run xju_elevator elevator_trial.py full blocker laser_lost link_lost_riding
# 全部，要两个多小时
ros2 run xju_elevator elevator_trial.py all
```

机器人从一楼出发，每个项目都从它现在所在的楼层开始，去离得最远的那一层，所以可以任意组合、任意顺序。

用机械臂的项目，启动仿真时要加上 `arm:=true`，不加就跳过。让它偶尔按空，检查会不会重试：

```bash
ros2 launch xju_simu elevator_world_launch.py gui:=false scene:=empty arm:=true miss_every:=4
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| 项目 | `up down` | 要跑的项目，可以写多个，`all` 表示全部。`-h` 列出每个项目的说明 |
| `--timeout` | 600 | 每个项目最多多少秒，仿真时间 |

### 项目
**正常情况**

| 项目 | 内容 |
| --- | --- |
| `up`、`down`、`middle` | 去五楼、一楼、三楼 |
| `standard` | 去四楼。它和三楼布置完全一样，激光分不出来，要靠高度、标签或者电梯报告的楼层 |

**有人**，乘客怎么走见 [elevator_passenger_node](../../xju_simu/doc/elevator_passenger_node.md)

| 项目 | 内容 | 机器人应该 |
| --- | --- | --- |
| `everyday` | 平常的样子，三个人在各层之间来来往往 | 和他们一起坐，互相避让 |
| `leaving` | 门一开，里面的两个人正要出来 | 等他们出来再进 |
| `rider` | 有人一直站在轿厢的角上 | 停到另一边 |
| `full` | 轿厢满了 | 放电梯走，等下一趟 |
| `rush` | 正要进去，有人抢先进去占了位置 | 换个位置，或者退回来再进 |
| `squeeze` | 走到门口了，里面的人往中间挪了一步，没有位置了 | 按住门退出来，等下一趟 |
| `queue` | 门两边都有人在等 | 排在他们后面，让他们先进 |
| `spot_taken` | 候梯点站着人 | 换一个候梯点 |
| `via_in`、`via_out` | 中途有人上来、有人下去 | 留在原地 |
| `step_out` | 中途有人要下，自己正好挡着 | 先出来让他，再进去 |
| `door_held` | 中途有人要下，但是没有动，只是按着开门键 | 门开了 10 s 电梯还不走，出来让一下 |
| `boarding` | 自己停在靠门的一边，中途有人上来，没有人要下 | 留在原地，不能以为他要下 |
| `first_out` | 后面的人和自己到同一层，被自己挡着 | 自己先出去 |
| `doorside` | 门边一直站着一个人 | 从另一边进去、出来 |
| `between` | 两边和门边都站着人，只有中间停得下 | 停到中间 |
| `blocker` | 到站时有人站在门口，过一会儿才让开 | 提示，等他让开 |
| `stubborn` | 到站时有人站在门口一直不走 | 跟着坐一程，回来再出去 |
| `crowd` | 到站时外面的人抢着进来 | 等他们进来再出去 |
| `walker` | 有人在大厅里走来走去 | 绕开他 |

**和电梯的通信**

| 项目 | 内容 |
| --- | --- |
| `link_lost_call`、`link_lost_enter`、`link_lost_riding` | 通信断了：等电梯时、刚进轿厢时、走到一半时 |
| `link_frozen` | 通信卡住，一直是旧的状态 |
| `link_wrong` | 电梯报告的楼层一直差一层 |

**用机械臂**

| 项目 | 内容 |
| --- | --- |
| `arm` | 一直没有通信，全用机械臂按。接着上一趟跑的话，电梯就在这一层，按完门马上开 |
| `arm_away` | 同上，但是电梯在别的楼层，要等它来 |
| `arm_takeover` | 刚进轿厢通信断了，换成机械臂 |
| `arm_panel` | 有人站在呼梯面板前面：等一会儿还不走，就请他让一下 |
| `arm_leaving`、`arm_rider`、`arm_via_in` | 用机械臂，同时有人出来、有人站在里面、中途有人上来 |

**传感器**

| 项目 | 内容 |
| --- | --- |
| `laser_lost`、`laser_frozen`、`laser_blocked` | 二维激光断流、卡死、被挡住 |
| `lidar3d_lost` | 三维激光断流 |
| `lidar3d_lost_held` | 三维激光断流，看不到身后，后面又有人中途要下，和 `door_held` 一样 |
| `lidars_lost`、`lidars_lost_all` | 两种激光都断流：在轿厢里时、从头开始 |
| `camera_lost` | 相机断流 |
| `imu_lost`、`imu_lost_riding`、`imu_frozen`、`imu_bias` | IMU 断流、坐到一半时断流、卡死、读数偏了 3 m/s² |
| `barometer_lost`、`barometer_lost_riding`、`barometer_drift` | 气压计断流、坐到一半时断流、每秒漂 5 Pa |
| `imu_barometer_lost` | IMU 和气压计都断流 |
| `imu_gap` | 电梯走的时候 IMU 断了两次，0.4 s 和 1.5 s |
| `ranging_lost`、`ranging_lost_cabin` | 三种测距传感器全坏一阵子：候梯时、在轿厢里时 |
| `odom_lost`、`odom_frozen` | 里程计断流、卡死一阵子 |

**看身后的传感器**，[倒着进](elevator_coordinator_node.md#倒着进) 时才有影响

| 项目 | 内容 |
| --- | --- |
| `back_camera_lost`、`back_lidar3d_lost` | 后相机、三维激光只剩一个，里面还有人要出来：照样倒着进 |
| `back_blind` | 等电梯时两个都坏了：转过来朝着门，正着进 |
| `back_blind_enter` | 正在往里倒时两个都坏了：停下、出来，转过来再进 |

**不一样的电梯、不一样的地方**，走到一半通信也断了，升降了多少只能自己判断

| 项目 | 内容 |
| --- | --- |
| `two_speed`、`two_speed_imu` | 双速梯，停层前以 0.2 m/s 爬行 1.5 s：传感器都正常、气压计没有数据 |
| `highland` | 气压像在昆明一样低，IMU 又没有数据 |

**几样一起坏**

| 项目 | 内容 |
| --- | --- |
| `imu_barometer_link_lost` | IMU、气压计坏了，走到一半通信也断了 |
| `only_laser` | 再加上相机，只剩激光能判断楼层 |
| `camera_frozen` | IMU、气压计坏了，通信断了，相机还卡在看得到旧标签的画面上 |
| `drift_link_wrong` | 气压计在漂，电梯报告的楼层又差一层 |

故障由 [sensor_fault_node](../../xju_simu/doc/sensor_fault_node.md) 制造。

### 怎么算通过
动作返回成功，而且用仿真里的真实位置核对：

- 在目标楼层，离目标不超过 0.35 m，朝向差不超过 20°
- 从头到尾没有碰到人。人按半径 0.18 m 的圆算，备注里写着最近的时候车体离人多远
- 有的项目还要求真的经过某个阶段，比如 `full` 要放电梯走过（`LET_GO`），`step_out` 要出来让过人（`STEP_OUT`）；有的不能经过，比如 `boarding` 没有人要下，就不能出来（`STEP_OUT`）。用机械臂时停的地方、等的地方不一样，`step_out`、`squeeze` 不要求这一条，也不要求说等下一趟
- `step_out`、`via_out` 里中途要下的人，真的在那一层下去了
- 升降检测没有把高度算错 1 m 以上，说不知道可以。`up`、`down` 这些传感器够用的项目，要求每趟都给出可信的高度，没有停不能说停了，停稳 4 s 以内要知道。备注里写着每趟和真实的高度差多少、停稳多久知道的
- 该说的话都说了，也没有说错楼层：进去之前说过去几楼，出来之前说过要出来，说“快到了”的时候离目标不到一层。有的项目还要求说过某一句，比如 `via_in` 中途停靠时要说自己还没到，那时候正好在按楼层的，说了要按几楼也算

备注里还写着每次上车占用电梯多久：从门开到电梯出发几秒，其中车全进去用了几秒、再过几秒停好、在里面一共转了多少度。都按仿真里的真实位姿算。

每走到一个阶段也会打印这时的定位误差。有失败的项目时，程序的返回值是 1，可以放进自动测试。
