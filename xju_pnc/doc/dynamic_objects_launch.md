## dynamic_objects_launch.py / dynamic_objects_control_node
在已经启动的仿真里放一个方块、一个圆柱、一个球，让它们沿 x 方向来回穿行，用来测试避障和目标跟踪。

### 运行

```bash
# 终端 1，要用空间够大的场景
ros2 launch xju_simu bigscene_launch.py
# 终端 2
ros2 launch xju_pnc dynamic_objects_launch.py
```

模型已经在场景里、只想让它们动起来时，单独运行控制节点（还要自己桥接移动模型的服务）：

```bash
ros2 run ros_gz_bridge parameter_bridge /world/default/set_pose@ros_gz_interfaces/srv/SetEntityPose
ros2 run xju_pnc dynamic_objects_control_node
```

### launch 的参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `range` | `5.0` | 在 x = ±range 之间走，m |

### 节点的参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `world` | `default` | Gazebo 里场景的名字 |
| `range` | `5.0` | 同上 |

### 三个障碍物

| 模型 | y | 速度 |
| --- | --- | --- |
| `unit_box`，1 m 见方 | 2.0 | 0.5 m/s |
| `unit_cylinder`，直径 1 m | -3.0 | -0.6 m/s |
| `unit_sphere`，直径 1 m | -5.0 | 0.8 m/s |

走到头就从另一边重新开始。位置是直接设定的，不受碰撞影响，会穿过墙，也会顶开小车。

### 对应原工程
`pnc/node/dynamic_objects_control_node.cpp`，原来编译出来叫 `xju_doc_node`
