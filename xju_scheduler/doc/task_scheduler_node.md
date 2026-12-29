## task_scheduler_node
给一台或者几台机器人派活、安排充电。哪台做哪件、先做哪件、什么时候去充电，都由它定；怎么走、怎么坐电梯还是每台机器人自己的 `/go_to_floor`。

### 运行
[scheduler_launch.py](scheduler_launch.md) 已经启动它。不用 Gazebo 先看看它怎么工作，用 [fleet_sim_launch.py](fleet_sim_launch.md)。

### 提任务

```bash
# 从一楼取一件急件，送到五楼
ros2 service call /scheduler/add_task xju_interfaces/srv/AddTask "{name: 化验单, urgency: 0,
  from_floor: F1, from_pose: {x: 1.0, y: 0.0, yaw: 0.0}, to_floor: F5, to_pose: {x: 0.5, y: 2.0, yaw: 0.0}}"
# 三楼巡检一次，在那里停 5 分钟，不急
ros2 service call /scheduler/add_task xju_interfaces/srv/AddTask "{name: 巡检, urgency: 2,
  from_floor: F3, from_pose: {x: 3.4, y: -4.9, yaw: 2.1}, load_time: 300.0}"
# 看进度和电量
ros2 topic echo /scheduler/state
```

| 字段 | 说明 |
| --- | --- |
| `urgency` | 0 急件，1 普通，2 不急 |
| `from_floor`、`from_pose` | 在哪里取，那一层地图里的位置 |
| `to_floor`、`to_pose` | 送到哪里。只在一个地方干活就不填 |
| `load_time`、`unload_time` | 在取货、送到的地方停多久 s，0 用默认的 |
| `due` | 多久之内要做完 s，0 按缓急用默认的：10 min、30 min、3 h |

还没有开始做的可以取消：`ros2 service call /scheduler/cancel_task xju_interfaces/srv/CancelTask "{id: 3}"`。

### 什么时候派活
- 来了新任务：空着的和正在充电的机器人，按离得近不近挨个问一遍
- 有机器人做完了
- 空着的每 3 min 再问一次，正在充电的每 10 min 再问一次

每次先列出能选的安排，再由规则或者网络选一个，用哪个在[启动时](scheduler_launch.md)定。能选的有：做某一件任务，去充电或者接着充，先等着。

不急着做的任务，两种办法都可能先放着，等顺路或者电梯空的时候再做，赶在期限以前做完。想早点做完，就把 `due` 填短。没有活的时候，规则法让机器人马上回去充电；网络不急着充，让它停在最后干活的地方等，电量低了才回去。

### 电量底线
不管用哪种办法派活都越不过去：

- 做完再回到充电桩，剩不到 15% 的任务不列出来
- 再等 10 min 就回不去了，不许再等着，要去充电
- 充电桩都占着，就请充得最满的那台挪到 `parking_pose`
- 充到 30% 才可以离开

### 出了问题怎么办
- 刚启动：收到电量、知道在哪一层、`/go_to_floor` 也准备好了，才给这台机器人派活。启动的先后没有关系
- 走不过去：隔 5 s 再试，三次都不行就停用这一台，日志里报错。东西还没取到的话，任务马上交给别的机器人；已经取到了就标成 `FAILED`，要人去处理。处理好以后让它接着干活：

  ```bash
  ros2 service call /scheduler/resume std_srvs/srv/Trigger
  ```

- 30 s 没有收到电量，或者 `/go_to_floor` 没有了：手头的做完就不再派给它，恢复了再派
- 网络文件读不了，或者机器人超过 4 台：自动改用规则法，日志里报错
- 重新启动以后，没做完的任务不会自己恢复，要重新提

### 参数
在 [config/scheduler.yaml](../config/scheduler.yaml) 里，每一项都有说明。楼层名、高度和电梯在每一层的位置，用 `xju_elevator` 的 `elevator.yaml`。

`profile_file` 填一个文件名以后，机器人每坐一趟电梯都会记下等了多久，慢慢学出这栋楼什么时候挤，下次启动接着用。

### 话题、服务和动作
一台机器人时用下面的名字；几台时前面加上机器人的名字，例如 `/robot1/go_to_floor`。

- 动作（调用）：`/go_to_floor`
- 订阅：`/battery_state`（`percentage` 是 0 到 1）；`/elevator/floor_state`，刚启动时在哪一层；`/elevator/stage`，用来量等电梯等了多久

不管几台都是下面的名字：

- 服务：`/scheduler/add_task`、`/scheduler/cancel_task`、`/scheduler/resume`
- 发布：`/scheduler/state`，每秒一次，没做完的任务加上最近做完的 20 件，还有每台机器人的电量和在做什么。看板接它就行
