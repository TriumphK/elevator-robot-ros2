## elevator_launch.py
定位 + 导航 + 楼层标签识别 + 乘电梯，乘电梯时用这一个就够了。

### 运行前

```bash
sudo apt install ros-jazzy-apriltag-ros ros-jazzy-rmf-lift-msgs alsa-utils pulseaudio-utils
```

### 运行

```bash
# 终端 1：仿真
ros2 launch xju_simu elevator_world_launch.py
# 终端 2
ros2 launch xju_elevator elevator_launch.py
```

终端 2 里出现 `Sensor ... is ok` 和 `Managed nodes are active` 就可以发目标了：

```bash
# 去五楼，走到那一层地图的 (0, 0)
ros2 action send_goal --feedback /go_to_floor xju_interfaces/action/GoToFloor "{floor: F5, use_pose: true, pose: {x: 0.0, y: 0.0, yaw: 0.0}}"
# 只到三楼，出了电梯就结束
ros2 action send_goal --feedback /go_to_floor xju_interfaces/action/GoToFloor "{floor: F3}"
```

![RViz 里看到的乘梯过程](../../doc/images/elevator_rviz.jpg)

RViz 里画出了轿厢、门（绿色开着，红色关着，灰色看不清）、候梯点、轿厢里几个可以停的位置、出梯点，旁边写着现在的楼层和阶段。

`F1` 到 `F5` 是 `config/elevator.yaml` 里的楼层名。在同一层里走动，也可以直接用 RViz 的 2D Goal Pose。

路上看它在做什么：

```bash
ros2 topic echo /elevator/stage          # 现在在哪一步
ros2 topic echo /elevator/car_state      # 电梯报告的楼层和门，通信好不好
ros2 topic echo /elevator/prompt         # 对人说的话
ros2 topic echo /elevator/floor_state    # 在几楼，怎么判断的
ros2 topic echo /sensor_health           # 每个传感器好不好
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `params_file` | `config/elevator.yaml` | 楼层和电梯的配置，几个节点共用 |
| `voice` | `true` | 要不要出声。`false` 时说的话只发到 `/elevator/prompt` |
| `voice_file` | `config/elevator_voice.yaml` | 机器人说的每一句话 |
| `voice_dir` | 功能包里的 `voice` | 录音放在哪里 |
| `initial_floor` | `F1` | 启动时在哪一层 |
| `map` | `elevator_f1.yaml` | 启动时那一层的地图，要和 `initial_floor` 对应。`xju_slam/map` 目录下的文件名，或者完整路径 |
| `tag` | `true` | 是否识别楼层标签。没有贴标签、没有相机时用 `false` |
| `rviz` | `true` | 是否打开 RViz |

AMCL 从地图的 (0, 0) 开始定位。启动时小车不在那里，就在 RViz 里用 2D Pose Estimate 指定一下。

### 操作电梯的办法
`config/elevator.yaml` 里的 `controls` 决定用哪些办法，排在前面的先用，用不了自动换后面的：

| 办法 | 什么时候能用 | 怎么试 |
| --- | --- | --- |
| `link` | 收得到电梯的状态，电梯不在消防、检修模式 | 仿真默认就是它 |
| `arm` | 有节点提供动作 `/press_button` | 启动仿真时加 `arm:=true`，再让通信断开 |
| `person` | 一直能用，靠说话请人帮忙 | 把 `controls` 改成 `["person"]`，启动仿真时加 `attendant:=true` |

默认是 `["link", "arm"]`：平时靠通信，断了就用机械臂，两样都没有就等通信恢复，不会找人帮忙。想让人兜底，就改成 `["link", "arm", "person"]`。

想平时就用机械臂，把顺序换成 `["arm", "link"]`：按钮都由机械臂按，不给电梯发要求；通信好着的话，只看它报告的楼层和门。机械臂用不了了，才换成通信。人多的时候也坐得上，它会在门边等，[紧跟着前面的人进出](elevator_coordinator_node.md#跟着人进出)。

让通信断开，看它怎么办：

```bash
ros2 service call /set_fault xju_interfaces/srv/SetFault "{sensor: lift, mode: drop}"
```

- 通信怎么接到真的电梯上：[elevator_link_node](elevator_link_node.md#接真的电梯)
- 机械臂要做什么：[button_arm_node](../../xju_simu/doc/button_arm_node.md#换成真的机械臂)

### 让一个传感器出故障
仿真里可以随时让传感器坏掉，看它怎么换备用的，见 [sensor_fault_node](../../xju_simu/doc/sensor_fault_node.md)：

```bash
ros2 service call /set_fault xju_interfaces/srv/SetFault "{sensor: laser, mode: drop}"
# 恢复
ros2 service call /set_fault xju_interfaces/srv/SetFault "{sensor: all, mode: none}"
```

### 启动的节点
- [navigation_launch.py](../../xju_pnc/doc/navigation_launch.md) 里的 AMCL、Nav2、RViz，另外叠加了 `config/elevator_nav.yaml`
- `sensor_guard`、`ride_detector`、`elevator_link`、`floor_manager`、`elevator_coordinator`、`voice`，见 [elevator_nodes_launch.py](elevator_nodes_launch.md)
- `apriltag`：识别楼层标签

Nav2 的速度先发到 `/cmd_vel_smoothed`，由 `sensor_guard` 检查以后再发到 `/cmd_vel`。

### 换成自己的楼
1. **建图**：每一层都把电梯停在这一层、门开着，用 [mapping_launch.py](../../xju_slam/doc/mapping_launch.md) 建图并保存。各层的地图坐标系互不相干，不用对齐
2. **写配置**：复制一份 `config/elevator.yaml`，改下面这些

   | 内容 | 怎么得到 |
   | --- | --- |
   | `floors` 和每一层的 `map` | 楼层名自己起，从低到高排；`map` 写地图的完整路径，或者放到 `xju_slam/map` 下面写文件名 |
   | `height` | 每层地面离最低一层多高，误差不要超过 0.3 m。看图纸，或者坐一趟电梯看 `/elevator/ride_state` 的 `height` |
   | `elevator_pose` | 轿厢中心在这一层地图里的位姿。RViz 里打开地图，用 Publish Point 点轿厢的四个角，取中间；朝向是从轿厢里朝门外看 |
   | `tag_frame` | 这一层标签的名字，没有就写 `""` |
   | 电梯尺寸 | 卷尺量轿厢内部和门宽，`door_outer` 从轿厢内壁量到厅门门套外侧 |
   | `park_spots` | 轿厢里可以停的位置，从前往后找第一个空着的。轿厢大小不一样时要改，离墙至少 0.45 m，不然掉不了头 |
   | `waiting_offsets`、`beside_offsets`、`look_offset`、`exit_offset` | 候梯点、门边（用机械臂时在这里等）、门前面、出梯点，一般不用改。候梯点、门边那里有东西，就给那一层单独写 `waiting_poses`、`beside_poses` |
   | `lift_floor` | 电梯那边怎么叫这一层，和楼层名一样就不用写 |
   | `panel_offset`、`cabin_panel_pose`、`spare_panel_poses`、`alone_panel_pose` | 用机械臂按按钮时停在哪里，正对着面板那面墙。后三个都在轿厢里：平时用的，旁边站着人时换的，倒着进、没有别人时用的，[怎么选](elevator_coordinator_node.md#用机械臂时停在哪里) |
   | `pa_per_meter` | 0 表示按测到的气压算，一般不用改 |

3. **贴标签**：每一层正对电梯门、从轿厢里看得到的地方贴一张 AprilTag 36h11，编号每层不同，改 `config/elevator_tag.yaml` 里的编号和边长。0 到 5 号的图片在 `xju_simu/media/textures/`，可以直接打印，其他编号从 [apriltag-imgs](https://github.com/AprilRobotics/apriltag-imgs) 下载。不贴也能用，把 `tag` 设成 `false`，只靠高度和激光判断
4. **接电梯**：通信还是机械臂，见[上面](#操作电梯的办法)
5. **接传感器**：话题名对不上就在 `elevator_nodes_launch.py` 里加 `remappings`。要哪些话题见 [sensor_guard_node](sensor_guard_node.md#话题)。没有气压计也能用，它会一直报 `barometer` 没有数据
6. **接喇叭**：楼层不是 `F1` 到 `F5` 的话，要按自己的楼层[重新录音](make_voice.md)。声音开多大、说法合不合适，到现场听一听再定，见 [voice_node](voice_node.md#用在真车上)

启动时写上自己的配置：

```bash
ros2 launch xju_elevator elevator_launch.py use_sim_time:=false params_file:=/home/me/my_building.yaml initial_floor:=F1 map:=/home/me/map/f1.yaml
```

先让机器人在轿厢里跟着坐几趟，看 `/elevator/ride_state` 的高度和 `/elevator/floor_state` 的楼层对不对，再让它自己走。

### 常见问题
- **一直停在 `WAIT_CALL`，电梯不来**：看 `/elevator/car_state` 的 `connected`。是 `false` 就看 `detail` 写的原因；仿真里是 `xju_simu` 的 `elevator_server_node` 在收发，看它有没有启动。是 `true` 就看 `destination` 是不是机器人现在这一层
- **门开了却不进去**：看 RViz 里轿厢的框和激光有没有对上。差得多，是 `elevator_pose` 或者电梯尺寸不对；`/elevator/door` 一直是 `closed`，多半是 `door_outer` 太大
- **里面有位置，它却说“我等下一趟”**：激光在那个位置或者去的路上看到了东西，RViz 里能看到是什么。轿厢小，就把 `park_spots` 改成合适的位置
- **用机械臂时总是赶不上，门先关了**：量一下门开着多久。按钮离门远、机器人转得慢，都会来不及。能省的在机器人自己这边：机械臂够得着的话，把 `panel_offset` 写得离门近一些；底盘转得动的话，把 `elevator_nav.yaml` 里的转速调快
- **听不到声音**：先看 `/elevator/prompt` 有没有话，再看终端里 `voice` 的警告。写着 `No recordings` 是没有录音，写着 `Cannot speak` 是没有装播放程序或者没有接喇叭，见 [voice_node](voice_node.md)
- **目标没有被接受**：终端里有原因，一般是楼层名写错了，或者上一个目标还没有结束
