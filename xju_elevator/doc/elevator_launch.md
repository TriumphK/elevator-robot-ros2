## elevator_launch.py
定位 + 导航 + 楼层标签识别 + 乘电梯，乘电梯时用这一个就够了。

### 运行前

```bash
sudo apt install ros-jazzy-apriltag-ros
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
# 去二楼，走到那一层地图的 (0, 0)
ros2 action send_goal --feedback /go_to_floor xju_interfaces/action/GoToFloor "{floor: F2, use_pose: true, pose: {x: 0.0, y: 0.0, yaw: 0.0}}"
# 只到三楼，出了电梯就结束
ros2 action send_goal --feedback /go_to_floor xju_interfaces/action/GoToFloor "{floor: F3}"
```

![RViz 里看到的乘梯过程](../../doc/images/elevator_rviz.jpg)

RViz 里画出了轿厢、门（绿色开着，红色关着，灰色看不清）、候梯点、停车点、出梯点，旁边写着现在的楼层和阶段。

`F1`、`F2`、`F3` 是 `config/elevator.yaml` 里的楼层名。在同一层里走动，也可以直接用 RViz 的 2D Goal Pose。

路上看它在做什么：

```bash
ros2 topic echo /elevator/stage          # 现在在哪一步
ros2 topic echo /elevator/prompt         # 对人说的话
ros2 topic echo /elevator/floor_state    # 在几楼，怎么判断的
ros2 topic echo /sensor_health           # 每个传感器好不好
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `params_file` | `config/elevator.yaml` | 楼层和电梯的配置，四个节点共用 |
| `initial_floor` | `F1` | 启动时在哪一层 |
| `map` | `elevator_f1.yaml` | 启动时那一层的地图，要和 `initial_floor` 对应。`xju_slam/map` 目录下的文件名，或者完整路径 |
| `tag` | `true` | 是否识别楼层标签。没有贴标签、没有相机时用 `false` |
| `rviz` | `true` | 是否打开 RViz |

AMCL 从地图的 (0, 0) 开始定位。启动时小车不在那里，就在 RViz 里用 2D Pose Estimate 指定一下。

### 让一个传感器出故障
仿真里可以随时让传感器坏掉，看它怎么换备用的，见 [sensor_fault_node](../../xju_simu/doc/sensor_fault_node.md)：

```bash
ros2 service call /set_fault xju_interfaces/srv/SetFault "{sensor: laser, mode: drop}"
# 恢复
ros2 service call /set_fault xju_interfaces/srv/SetFault "{sensor: all, mode: none}"
```

### 启动的节点
- [navigation_launch.py](../../xju_pnc/doc/navigation_launch.md) 里的 AMCL、Nav2、RViz，另外叠加了 `config/elevator_nav.yaml`
- `sensor_guard`、`ride_detector`、`floor_manager`、`elevator_coordinator`，见 [elevator_nodes_launch.py](elevator_nodes_launch.md)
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
   | `park_pose`、`waiting_offset`、`exit_offset` | 停车点、候梯点、出梯点，一般不用改。候梯点那里有东西，就给那一层单独写 `waiting_pose` |
   | `pa_per_meter` | 真实环境 20 °C 左右是 11.8，仿真是 12.0 |

3. **贴标签**：每一层正对电梯门、从轿厢里看得到的地方贴一张 AprilTag 36h11，编号每层不同，改 `config/elevator_tag.yaml` 里的编号和边长。0 到 3 号的图片在 `xju_simu/media/textures/`，可以直接打印，其他编号从 [apriltag-imgs](https://github.com/AprilRobotics/apriltag-imgs) 下载。不贴也能用，把 `tag` 设成 `false`，只靠高度和激光判断
4. **接传感器**：话题名对不上就在 `elevator_nodes_launch.py` 里加 `remappings`。要哪些话题见 [sensor_guard_node](sensor_guard_node.md#话题)。没有气压计也能用，它会一直报 `barometer` 没有数据
5. **接提示**：把 `/elevator/prompt` 里的 `text` 交给语音播报或者屏幕
6. **接回答**：机器人问“现在是几楼”时，让人在屏幕上点，再调用服务 `/elevator/set_floor`

   ```bash
   ros2 service call /elevator/set_floor xju_interfaces/srv/SetFloor "{floor: F2}"
   ```

启动时写上自己的配置：

```bash
ros2 launch xju_elevator elevator_launch.py use_sim_time:=false params_file:=/home/me/my_building.yaml initial_floor:=F1 map:=/home/me/map/f1.yaml
```

先让机器人在轿厢里跟着坐几趟，看 `/elevator/ride_state` 的高度和 `/elevator/floor_state` 的楼层对不对，再让它自己走。

### 常见问题
- **一直提示“请帮我按一下电梯”，没有人按**：仿真里是 `xju_simu` 的 `elevator_attendant_node` 在按，看它有没有启动。想自己按：`ros2 topic pub --once /elevator_sim/press std_msgs/msg/Int32 "{data: 0}"`，0 是最低一层
- **门开了却不进去**：看 RViz 里轿厢的框和激光有没有对上。差得多，是 `elevator_pose` 或者电梯尺寸不对；`/elevator/door` 一直是 `closed`，多半是 `door_outer` 太大
- **提示“电梯里位置不够”**：激光在进去的路上看到了东西，RViz 里能看到是什么
- **目标没有被接受**：终端里有原因，一般是楼层名写错了，或者上一个目标还没有结束
