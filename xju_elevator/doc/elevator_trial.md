## elevator_trial.py
乘梯自动测试：在仿真里让机器人一趟一趟地坐电梯，每一趟让不同的传感器出故障，最后列一张表。只能在仿真里用。

### 运行

```bash
# 终端 1
ros2 launch xju_simu elevator_world_launch.py gui:=false
# 终端 2
ros2 launch xju_elevator elevator_launch.py
# 终端 3：先跑正常情况
ros2 run xju_elevator elevator_trial.py up down
# 再跑几种故障
ros2 run xju_elevator elevator_trial.py laser_lost imu_barometer_lost
# 全部，要一个多小时
ros2 run xju_elevator elevator_trial.py all
```

机器人从一楼出发，每个项目都从它现在所在的楼层开始，所以可以任意组合、任意顺序。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| 项目 | `up down` | 要跑的项目，可以写多个，`all` 表示全部 |
| `--timeout` | 420 | 每个项目最多多少秒，仿真时间 |

### 项目

| 项目 | 内容 |
| --- | --- |
| `up`、`down`、`middle` | 正常情况，去三楼、一楼、二楼 |
| `laser_lost`、`laser_frozen`、`laser_blocked` | 二维激光断流、卡死、被挡住 |
| `lidar3d_lost` | 三维激光断流 |
| `lidars_lost`、`lidars_lost_all` | 两种激光都断流：在轿厢里时、从头开始 |
| `imu_lost`、`imu_lost_riding`、`imu_frozen`、`imu_bias` | IMU 断流、坐到一半时断流、卡死、读数偏了 3 m/s² |
| `barometer_lost`、`barometer_lost_riding`、`barometer_drift` | 气压计断流、坐到一半时断流、每秒漂 5 Pa |
| `imu_barometer_lost`、`imu_barometer_lost_riding` | IMU 和气压计都断流：从头开始、坐到一半时 |
| `imu_barometer_camera_lost` | IMU、气压计、相机都断流 |
| `camera_lost`、`camera_frozen` | 相机断流；相机卡在看得到标签的画面上，同时 IMU、气压计断流 |
| `ranging_lost`、`ranging_lost_cabin` | 三种测距传感器全坏一阵子：候梯时、在轿厢里时 |
| `odom_lost`、`odom_frozen` | 里程计断流、卡死一阵子 |

故障由 [sensor_fault_node](../../xju_simu/doc/sensor_fault_node.md) 制造。

### 测试“问人”
几种办法都判断不出楼层时，机器人会问人。仿真里标签和激光总能认出来，要让它问人，就把这两样关掉：

```bash
# 复制一份配置，在 initial_floor 下面加上 use_tag: false 和 use_laser: false
cp $(ros2 pkg prefix --share xju_elevator)/config/elevator.yaml ~/ask.yaml
ros2 launch xju_elevator elevator_launch.py params_file:=$HOME/ask.yaml
ros2 run xju_elevator elevator_trial.py imu_barometer_lost
```

备注里会多一句“问过楼层”。

### 怎么算通过
动作返回成功，而且用仿真里的真实位置核对：在目标楼层，离目标不超过 0.35 m，朝向差不超过 20°。每走到一个阶段也会打印这时的定位误差。

有失败的项目时，程序的返回值是 1，可以放进自动测试。
