## tricycle_launch.py
简单室内场景加三轮车（前轮既驱动又转向，后面两个从动轮），同时加载控制器、打开键盘遥控窗口。

### 运行

```bash
ros2 launch xju_simu tricycle_launch.py
# 不开遥控窗口，例如准备用导航控制
ros2 launch xju_simu tricycle_launch.py teleop:=false
```

点一下遥控窗口让它获得焦点，按住 `W` `A` `S` `D` 行驶，松开停车，`Q` 退出。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `x_pos` | `0.0` | 小车初始位置，单位 m |
| `y_pos` | `0.0` | 同上 |
| `z_pos` | `0.07` | 轮子半径是 0.07 m，这个高度刚好着地 |
| `gui` | `true` | `false` 时不开 Gazebo 界面 |
| `teleop` | `true` | 是否打开键盘遥控窗口 |

### 和阿克曼小车的区别
- 车上是 16 线激光 `/vlp_points`，没有 `/scan`，所以定位要用三维的 `amcl3d`
- 控制器只有一个前轮速度和一个前轮转角
- 指令的传递方式相同，见 [ackermann_launch.py](ackermann_launch.md)

### 正常现象

```bash
ros2 control list_controllers     # 三个控制器都是 active
ros2 topic hz /vlp_points         # 10 Hz 左右
```

### 对应原工程
`simu/launch/tricycle.launch`。配套的导航是 [nav2_tricycle_launch.py](../../xju_pnc/doc/nav2_tricycle_launch.md)，导航时启动仿真要加 `teleop:=false`。
