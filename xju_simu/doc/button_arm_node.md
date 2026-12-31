## button_arm_node
仿真里代替机械臂的节点，提供动作 `/press_button`：把电梯的按钮按下去。装上真的机械臂以后，由机械臂自己的程序提供同名的动作，这个节点就不用启动了。

### 运行

```bash
ros2 launch xju_simu elevator_world_launch.py arm:=true
```

单独运行：

```bash
ros2 run xju_simu button_arm_node --ros-args -p use_sim_time:=true
```

机器人停在轿厢里的操纵盘前面时，可以直接叫它按：

```bash
ros2 action send_goal --feedback /press_button xju_interfaces/action/PressButton "{button: F3}"
```

看机器人不靠通信、全用机械臂坐一趟电梯：

```bash
# 断开和电梯的通信
ros2 service call /set_fault xju_interfaces/srv/SetFault "{sensor: lift, mode: drop}"
ros2 action send_goal /go_to_floor xju_interfaces/action/GoToFloor "{floor: F3}"
```

![用机械臂叫电梯](../../doc/images/elevator_arm.jpg)

仿真的模型上没有画出机械臂，只检查按不按得到。

### 动作 `/press_button`

| 字段 | 说明 |
| --- | --- |
| `button` | 厅外的 `up`、`down`，轿厢里的 `open`、`close`，或者楼层名 |
| 反馈 `stage` | `extend` 伸出、`press` 按下、`retract` 收回 |
| 结果 `success`、`message` | 按钮灯亮了才算成功 |

### 按得到的条件
按机器人在仿真里的真实位置检查，有一条不满足就缩回来，报告失败：

- 正对着面板那面墙，车头最多偏 23°
- 车体中心离墙 0.25 到 0.90 m，左右最多偏 0.5 m
- 车停稳了，按的过程中没有动
- 机器人和按钮之间没有人

按一次要 3 s：伸出 1.5 s，按 0.5 s，收回 1 s。

### 换成真的机械臂
提供同名的动作就行，乘梯流程不用改。它收到动作时，机器人已经在面板前面停住，停在哪里由 `elevator.yaml` 里的 `panel_offset`、`cabin_panel_pose`、`spare_panel_poses`、`alone_panel_pose` 定，按机械臂够得着多远来写。现在的数是给仿真用的，车体中心离墙 0.65、0.48、0.5、0.68、0.75 m，误差 0.2 m 以内；刚转完身，车头一般偏十几度以内，偶尔到二十几度。剩下的由机械臂的程序做：

1. 用相机找到按钮。看不到，或者偏得太多够不着，马上返回失败，流程会过 2 s 重新对准再叫它。手臂只能往前伸几厘米的话，让底盘直着靠近，按完再退回来
2. 灯已经亮着就不要按，直接返回成功：有的电梯连着按会取消登记
3. 确认伸手的地方没有人，再伸出去按
4. 灯亮了返回成功；没亮返回失败，流程隔 2 s 重新对准，再叫它按一次。还不行，在厅外就退开重新走过来，在轿厢里过 20 s 再来
5. 返回之前把手臂收好。返回以后机器人马上就走，电梯运行时手臂不能伸着

不要去按报警键、消防开关。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `floors` | `[F1, F2, F3, F4, F5]` | 楼层名，从低到高 |
| `floor_heights` | `[0.0, 4.5, 8.1, 11.7, 15.3]` | 每层地面的高度 m |
| `elevator_pose` | `[8.0, 0.0, 3.1416]` | 轿厢中心，世界坐标，朝向是从轿厢里朝门外看 |
| `cabin_size` | 1.6 | 轿厢边长 m |
| `hall_panel` | `[1.10, 0.75]` | 厅外呼梯面板的位置，电梯坐标系 |
| `cabin_panel` | `[0.35, -0.80]` | 轿厢里操纵盘的位置，电梯坐标系。在侧壁上，或者在门旁边，比如 `[0.78, -0.62]` |
| `reach` | `[0.25, 0.90]` | 车体中心离墙最近、最远多少能按到 m |
| `max_offset` | 0.5 | 左右最多偏多少 m |
| `max_angle` | 0.4 | 车头最多偏多少 rad |
| `person_distance` | 0.35 | 人离手臂多近就不按 m |
| `extend_time`、`press_time`、`retract_time` | 1.5、0.5、1.0 | 三步各要多久 s |
| `miss_every` | 0 | 每隔几次按空一次，用来检查重试，0 是不会按空。launch 里也有同名的参数 |

### 话题
- 订阅 `/sim/odom`、`/elevator_sim/state`、`/elevator_sim/people`
- 发布 `/elevator_sim/press`、`/elevator_sim/open_door`、`/elevator_sim/close_door`
