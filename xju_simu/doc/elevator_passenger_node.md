## elevator_passenger_node
仿真里的乘客，用来检查机器人会不会避让。他们和真的乘客一样，自己呼梯、选层，等门开了才走。

### 运行
[elevator_world_launch.py](elevator_world_launch.md) 已经启动它。单独运行：

```bash
ros2 run xju_simu elevator_passenger_node --ros-args -p use_sim_time:=true \
  -p config_file:=$(ros2 pkg prefix --share xju_simu)/config/elevator_passengers.yaml
```

需要 `/world/default/set_pose` 服务，由 `ros_gz_bridge` 提供。

### 换场面
怎么走写在 `config/elevator_passengers.yaml` 里，有很多个场面，随时可以换：

```bash
# 场面，机器人从哪一层出发，中途经过哪一层，去哪一层。后面三个不写就是一楼、三楼、五楼
ros2 topic pub --once /elevator_sim/scene std_msgs/msg/String "{data: full F1 F3 F5}"
```

| 场面 | 乘客怎么走 |
| --- | --- |
| `everyday` | 平常的样子，默认的场面：三个人在各层之间来来往往 |
| `empty` | 没有人 |
| `leaving`、`rider`、`full`、`rush`、`squeeze`、`queue`、`spot_taken`、`panel`、`via_in`、`via_out`、`step_out`、`door_held`、`boarding`、`first_out`、`doorside`、`between`、`blocker`、`stubborn`、`crowd`、`walker` | 每个检查一件事，[elevator_trial.py](../../xju_elevator/doc/elevator_trial.md#项目) 用它们，那里有说明 |

### 自己编一个场面
在 `elevator_passengers.yaml` 里照着写，编译一遍 `xju_simu` 就能用。位置都在电梯坐标系里：原点是轿厢中心，x 朝门外，y 朝左。比如机器人进了轿厢以后，一个人从三楼上来，到五楼下去：

```yaml
  my_scene:
    - start: [1.9, -0.9]        # 站在三楼的门旁边
      floor: F3
      steps:
        - robot: true           # 等机器人进了轿厢
        - call: true            # 呼梯
        - door: F3              # 等门开
        - walk: [[1.5, 0.0], [0.45, 0.2], [0.35, 0.55]]
        - press: F5
        - door: F5
        - walk: [[0.5, 0.1], [1.6, 0.0], [2.3, -2.6]]
```

最多 4 个人，由 `elevator_building.yaml` 的 `passengers` 决定。

- 走路时会绕开机器人，实在绕不过去就停下，等它让开。要去的地方正好停着机器人，走到它旁边就算到了。他们互相之间不避让
- 他们只是会移动的圆柱体，激光和相机都看得见

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `config_file` | 无 | 场面的文件，必须写 |
| `scene` | `everyday` | 启动时用哪个场面 |
| `count` | 4 | 场景里有几个乘客的模型 |
| `world` | `default` | Gazebo 场景的名字 |
| `floors` | `[F1, F2, F3, F4, F5]` | 楼层名，从低到高 |
| `floor_heights` | `[0.0, 4.5, 8.1, 11.7, 15.3]` | 每层地面的高度 m |
| `elevator_pose` | `[8.0, 0.0, 3.1416]` | 轿厢中心，世界坐标，朝向是从轿厢里朝门外看 |
| `cabin_size` | 1.6 | 轿厢边长 m |
| `speed` | 0.8 | 走路的速度 m/s |
| `keep_distance` | 0.12 | 和机器人的车体至少隔多远 m |

### 话题
- 订阅 `/elevator_sim/scene`、`/elevator_sim/state`、`/sim/odom`
- 发布 `/elevator_sim/press`、`/elevator_sim/people`（每个人的真实位置，给测试脚本和代替机械臂的节点用，机器人不用）
- 调用服务 `/world/default/set_pose` 移动模型
