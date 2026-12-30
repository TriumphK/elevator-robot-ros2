## navigation_launch.py
所有导航启动文件共用的部分：定位 + Nav2 + 任务节点 + RViz。平时用包装好的 [nav2_task_launch.py](nav2_task_launch.md) 等，想自己组合车型、规划器、定位方式时直接用它。

### 运行

```bash
# 差速小车 + 状态格子规划器 + 不要任务节点
ros2 launch xju_pnc navigation_launch.py planner_params:=planner_lattice.yaml \
    behavior_tree:=navigate_to_pose_lattice.xml tasks:=false rviz_config:=nav2.rviz

# 定位已经在别处启动
ros2 launch xju_pnc navigation_launch.py localization:=none
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `localization` | `2d` | `2d` / `3d` / `none` |
| `map` | `simple.yaml` | 二维地图，`localization:=2d` 时有效 |
| `vehicle_params` | `nav2.yaml` | `config` 目录下的车型参数，阿克曼和三轮车用 `ackermann.yaml` |
| `planner_params` | 和 `vehicle_params` 相同 | `config` 目录下的规划器参数，状态格子用 `planner_lattice.yaml` |
| `behavior_tree` | `navigate_to_pose.xml` | `behavior_trees` 目录下的行为树，状态格子规划器要配 `navigate_to_pose_lattice.xml` |
| `tasks` | `true` | 是否启动状态机、禁行区桥接、覆盖规划 |
| `cmd_vel_topic` | `cmd_vel` | 最终输出的速度话题 |
| `odom_topic` | `odom` | 里程计话题 |
| `rviz` | `true` | 是否打开 RViz |
| `rviz_config` | `nav2_task.rviz` | `rviz` 目录下的配置文件。`tasks:=false` 时要用 `nav2.rviz`：`nav2_task.rviz` 里点的目标点发给状态机，没有状态机时小车不会动 |

`config/nav2.yaml` 总是先加载，然后是 `vehicle_params`、`planner_params`，后加载的覆盖先加载的，所以这两个文件里只写不一样的部分。也可以写完整路径，用自己的参数文件。

### 启动的节点

| 节点 | 作用 |
| --- | --- |
| 定位 | 见 [localization_launch.py](../../xju_slam/doc/localization_launch.md) 或 [localization_3d_launch.py](../../xju_slam/doc/localization_3d_launch.md) |
| `planner_server` | 全局规划，含全局代价地图 |
| `controller_server` | 路径跟踪，含局部代价地图。`FollowPath` 走点到点的路径，平时用 MPPI（目标在侧面、后面时先原地转过去），配状态格子规划器时用纯跟踪；`TrackPath` 走录好的路径，用纯跟踪 |
| `behavior_server` | 等待、后退、直行 |
| `velocity_smoother` | 限制加速度 |
| `bt_navigator` | 点到点导航的行为树。想临时换控制器，往 `/controller_selector`（`std_msgs/String`，要用 `transient_local`）发它的名字，没有人发就用 `FollowPath` |
| `lifecycle_manager_navigation` | 依次激活上面几个 |
| `state_machine_node`、`nav2_bridge_node`、`path_planning_node` | `tasks:=true` 时才有 |

### 速度指令的去向

```
controller_server ─┐
behavior_server ───┼─> /cmd_vel_nav ──> velocity_smoother ──> /cmd_vel
state_machine ─────┘
```

加速度上限 0.5 m/s²、减速度 1.0 m/s² 在 `velocity_smoother` 里设。MPPI 自己的 `ax_max` 只用来限制采样轨迹，不要改小：改到 0.5 时采样散不开，小车会停在原地。

### 常调的参数（`config/nav2.yaml`）

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `footprint` | 见文件 | 车体轮廓，换车必改，全局和局部代价地图各一处 |
| `inflation_radius` | `0.36` | 膨胀半径，m |
| `obstacle_layer.min_obstacle_height`、`laser_2d.min_obstacle_height` | `-0.1` | 比它低的点不算障碍，高度从 `base_link` 算，m。两处都要比二维激光装的高度低，不然它看到的全部不算 |
| `FollowPath.vx_max`、`wz_max` | `1.0`、`0.5` | 点到点导航的最大速度。`velocity_smoother` 里的上限要一起改 |
| `TrackPath.desired_linear_vel` | `0.6` | 跟线速度 |
| `goal_checker.xy_goal_tolerance`、`yaw_goal_tolerance` | `0.2`、`0.1` | 到达判定，m、rad。改小 `xy_goal_tolerance` 时，`GoalAngleCritic.threshold_to_consider` 要一起改小，否则小车会停在终点旁边不动 |

### 用在自己的车上
要准备好：`base_link` 下的激光 TF、`odom -> base_link` 的 TF、`/odom`、`/scan`。没有 16 线激光时，把两个代价地图的 `observation_sources` 改成只留 `laser_2d`。启动时加 `use_sim_time:=false`。
