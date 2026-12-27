## ride_detector_node
用 IMU 和气压计判断电梯在不在动，停稳以后给出升降了多少米。不用接电梯的控制系统。

### 运行
[elevator_launch.py](elevator_launch.md) 已经启动它。单独运行：

```bash
ros2 run xju_elevator ride_detector_node --ros-args -p use_sim_time:=true
```

启动以后车要静止 2 s 用来标定重力，标定好之前 `state` 是 `UNKNOWN`。

### 怎么判断
- **IMU 和气压计都正常**：交互多模型（IMM），静止、变加速、匀速三个模型一直并行滤波，看哪个模型的概率大。停稳以后把整段数据重新滤一遍，算出高度变化和标准差，0.5 s 左右就有结果
- **另外单独用 IMU 算一遍**：两边对不上时照常报告停了，但是把 `reliable` 设成 `false`，由楼层管理用别的办法核对
- **IMU 坏了**，包括坐到一半时坏：看气压变化的快慢，晚 2 到 3 s 知道停了。开门会让气压又变一下，可能要更久，所以看到门开了就不再等
- **气压计坏了**：只用 IMU
- **气压计在漂**：电梯没有动，气压却一直往一个方向变，暂时不用它，稳定 10 s 以后再用
- **都坏了**：`state` 变成 `UNKNOWN`，乘梯流程改成看门

只在轿厢里、车停着的时候判断。小车自己在走，IMU 会受影响，这期间电梯动了由气压计补上。

小车刚停下，或者正转过去按按钮，电梯就走了，IMU 会错过起步，把停下来时的减速当成反方向的起步，以为电梯一直在走。所以 IMU 说在动的时候，也要看别的同不同意：

- **气压计正常**：4 s 了气压还没有变，就是晃了一下；气压变过，现在不变了，就是停了
- **气压计坏了**：看到门开着，就是停了。这一趟的高度不能用，`note` 是 `door_open`，由楼层管理看标签和激光重新判断。玻璃门会一直被看成开着，所以见过门关上才相信它开着

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `pa_per_meter` | 12.0 | 每升高 1 m 气压下降多少 Pa。真实环境 20 °C 左右是 11.8 |
| `calib_time` | 2.0 | 启动以后静止多久用来标定 s |
| `min_height` | 1.5 | 高度变化比它小，当作误触发 m |
| `max_ride_time` | 180.0 | 一趟最长多少 s |
| `acc_noise` | 0.08 | 加速度的标准差 m/s²，运行时会自己估计，这里是初值 |
| `baro_noise` | 3.0 | 气压的标准差 Pa |
| `disagree_height` | 2.0 | IMU 和气压计算出来的高度差超过它，或者超过 20%，算对不上 m |
| `still_time` | 0.5 | 车停了多久才开始判断 s |
| `still_speed` | 0.02 | 速度比它小算停着 m/s |
| `still_turn` | 0.05 | 角速度比它小算停着 rad/s |

`pa_per_meter` 写在 `config/elevator.yaml` 里。

### 话题
- 订阅 `/imu`、`/air_pressure`、`/odom`、`/sensor_health`、`/elevator/floor_state`（在不在轿厢里）、`/elevator/door`（门开着时不相信气压计说的升降；只用气压计时，门开了就是停了）
- 发布 `/elevator/ride_state`（`xju_interfaces/RideState`）：`state` 是 0 不知道、1 没动、2 在升降；`ride_count` 每停稳一次加 1，同时更新 `height` 等几项
- 发布 `/elevator/ride_debug`（`std_msgs/Float32MultiArray`）：加速度、升降速度、静止、变加速、匀速的概率，用 `rqt_plot` 看曲线

```bash
ros2 topic echo /elevator/ride_state
ros2 run rqt_plot rqt_plot /elevator/ride_debug/data[1]    # 升降速度
```

### 用在真车上
- IMU 要固定牢。有姿态输出就用姿态把加速度投影到竖直方向，没有就用平均加速度的方向，装歪了也能用
- 坐一趟电梯，看终端里的 `imu`、`barometer` 两个高度和实际楼高差多少。气压计差得多就调 `pa_per_meter`
