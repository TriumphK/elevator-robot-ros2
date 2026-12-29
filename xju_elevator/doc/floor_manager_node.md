## floor_manager_node
判断机器人在哪一层，换地图，保证换完以后定位是对的。平时也一直看激光和地图吻不吻合，定位跑偏了会重新对准。

### 运行
[elevator_launch.py](elevator_launch.md) 已经启动它。单独运行要带上配置，否则没有楼层表：

```bash
ros2 run xju_elevator floor_manager_node --ros-args -p use_sim_time:=true \
  --params-file $(ros2 pkg prefix --share xju_elevator)/config/elevator.yaml
```

### 怎么判断楼层
每一层有一个概率，几种证据合在一起算，超过 `min_probability` 才换地图：

| 证据 | 什么时候有 | 说明 |
| --- | --- | --- |
| 高度变化 | 电梯停稳 | 来自 `/elevator/ride_state` |
| 电梯报告的楼层 | 电梯停稳，通信正常 | 来自 `/elevator/car_state`，每次停靠只算 1 次 |
| 楼层标签 | 门开了 | 最多算 3 次 |
| 激光 | 门开了 | 从门口看出去的轮廓，和每一层的地图比，最多算 3 次 |
| 人 | 随时 | 服务 `/elevator/set_floor`，直接采用 |

- 每种证据都留了出错的余地。高度算错了，门开以后标签和激光能把它纠正过来，地图也跟着换
- 高度变化和电梯报告的对得上，停下来就能确定是几楼；对不上就先不换地图，等门开了看标签和激光
- IMU 和气压计都坏了，就靠电梯报告的升降和楼层。通信也断了，门关了 `min_trip_time` 以上又打开，就当作可能在任何一层，只靠标签和激光
- 门开着的时间加起来超过 `check_duration` 还判断不出来，`status` 变成 `UNKNOWN`，由乘梯流程决定怎么办
- 门关着还一直看得到外面的标签，说明相机的画面是旧的，先不相信它

### 怎么换地图
1. 调用 `map_server/load_map`。`load_timeout` 秒没有答复就重试，试 `load_retries` 次还不行，`status` 变成 `ERROR`
2. 机器人在轿厢里没有动，所以它在新地图里的位姿 = 那一层的 `elevator_pose` + 它相对轿厢的位姿，再用激光对准，发到 `/initialpose`
3. 确认定位跟上了，清空代价地图

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `initial_floor` | 第一层 | 启动时在哪一层，launch 里是 `F1` |
| `map_dir` | 空 | 地图目录，空的用 `xju_slam` 的 `map` 目录 |
| `global_frame` | `map` | 地图坐标系 |
| `base_frame` | `base_link` | 车体坐标系 |
| `camera_frame` | `camera_front_link` | 相机坐标系，用来看标签有多远 |
| `inside_margin` | 0.25 | 离轿厢壁多远才算在轿厢里 m。门关着的时候，在门里面就算 |
| `min_probability` | 0.95 | 概率超过它才换地图 |
| `check_duration` | 5.0 | 门开着看多久还判断不出来，就算判断不出来 s |
| `min_trip_time` | 4.0 | 电梯走一层至少要多少 s。门关上不到这么久又打开，楼层不会变 |
| `load_timeout` | 5.0 | 换地图等多久 s |
| `load_retries` | 3 | 换地图最多试几次 |
| `use_elevator` | `true` | 用不用电梯报告的楼层 |
| `use_tag` | `true` | 用不用标签 |
| `tag_timeout` | 0.6 | 多久以前看到的标签还算数 s |
| `tag_distance` | 5.0 | 多远以内的标签才算数 m |
| `use_laser` | `true` | 用不用激光判断楼层 |
| `lost_score` | 0.4 | 激光和地图的吻合程度比它低，持续 3 s，算定位跑偏了，在附近重新对准 |

楼层表、电梯尺寸的参数见 [config/elevator.yaml](../config/elevator.yaml) 里的注释。

### 话题和服务

| 名字 | 类型 | 说明 |
| --- | --- | --- |
| `/elevator/floor_state` | `xju_interfaces/FloorState` | 发布，在几楼、怎么判断的、在不在轿厢里 |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | 发布给 AMCL |
| `/elevator/set_floor` | `xju_interfaces/srv/SetFloor` | 服务，直接告诉它在几楼 |
| `/scan`、`/odom`、`/sensor_health`、`/elevator/ride_state`、`/elevator/car_state`、`/elevator/door`、TF | | 订阅 |

```bash
ros2 service call /elevator/set_floor xju_interfaces/srv/SetFloor "{floor: F2}"
```

在轿厢外面用这个服务换楼层，地图会换，但是位姿不会动，还要在 RViz 里用 2D Pose Estimate 指定一下。
