## xju_pnc
导航和任务功能包。底层用 Nav2 规划和控制，上面加了一个任务状态机：录路径、走路径、沿车道行驶、二维码停靠。

### launch

| 文件 | 作用 | 说明 |
| --- | --- | --- |
| `nav2_launch.py` | 差速小车点到点导航 | [说明](doc/nav2_launch.md) |
| `nav2_task_launch.py` | 点到点导航 + 任务状态机 + 禁行区 + 覆盖规划 | [说明](doc/nav2_task_launch.md) |
| `nav2_lattice_launch.py` | 同上，点到点导航换成状态格子规划器 | [说明](doc/nav2_lattice_launch.md) |
| `nav2_ackermann_launch.py` | 阿克曼小车 | [说明](doc/nav2_ackermann_launch.md) |
| `nav2_tricycle_launch.py` | 三轮车，用三维定位 | [说明](doc/nav2_tricycle_launch.md) |
| `navigation_launch.py` | 上面几个共用的部分 | [说明](doc/navigation_launch.md) |
| `dynamic_objects_launch.py` | 在仿真里放三个会动的障碍物 | [说明](doc/dynamic_objects_launch.md) |

### 可执行程序

| 程序 | 作用 | 说明 |
| --- | --- | --- |
| `state_machine_node` | 任务状态机 | [说明](doc/state_machine_node.md) |
| `nav2_bridge_node` | 禁行区请求同时转给两个代价地图，兼容 ROS 1 的目标点话题 | [说明](doc/nav2_bridge_node.md) |
| `wall_follow_node` | 沿墙走，不需要地图 | [说明](doc/wall_follow_node.md) |
| `dynamic_objects_control_node` | 控制动态障碍物来回移动 | [说明](doc/dynamic_objects_launch.md) |
| `mprim_to_lattice.py` | 把 SBPL 的运动基元转成 Nav2 的格式 | [说明](doc/mprim_to_lattice.md) |

### 插件
都只在 Nav2 原有的插件上改了一处，参数和原来相同。前两个在 `config/planner_lattice.yaml` 里用到，第三个在 [xju_elevator](../xju_elevator/README.md) 的 `config/elevator_nav.yaml` 里用到。

| 插件 | 原来的插件 | 改了什么 |
| --- | --- | --- |
| `xju_pnc::LatticePlanner` | `nav2_smac_planner::SmacPlannerLattice` | 补上路径里缺的点。相邻两点隔得太远时，Nav2 1.3.14 的 `controller_server` 会崩溃 |
| `xju_pnc::LatticeController` | `RegulatedPurePursuitController` | 前视距离随速度变化时，也能把路径在终点后面延长，停下来时车头更准 |
| `xju_pnc::EitherEndController` | `RotationShimController` | 车头、车尾都能走：先原地转到一头对着路，再交给里面的控制器。路长的哪一头近用哪一头，早一点动起来；1 m 以内的看哪一头一共转得少，到了以后还要转的也算上；终点就在脚下的，直接往近的那边转过去。换了目标就重新挑 |

### 参数文件

| 文件 | 内容 |
| --- | --- |
| `config/nav2.yaml` | 差速小车的全部 Nav2 参数，车体轮廓、膨胀半径、速度上限沿用原工程 |
| `config/ackermann.yaml` | 阿克曼、三轮车不一样的地方，叠加在 `nav2.yaml` 后面 |
| `config/planner_lattice.yaml` | 状态格子规划器和配套的控制器，叠加在最后面，三种车共用 |
| `config/xjureso005.mprim`、`.json` | 运动基元，后者由前者转换得到 |
| `behavior_trees/navigate_to_pose.xml` | 点到点导航的行为树，每秒重新规划一次 |
| `behavior_trees/navigate_to_pose_lattice.xml` | 配合状态格子规划器的行为树，目标变了或者路径被挡住时才重新规划 |

### 编译

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to xju_pnc
source install/setup.bash
```

### 替换过的功能包

| 原来 | 现在 |
| --- | --- |
| move_base、move_base_flex | Nav2 的 bt_navigator、controller_server、planner_server |
| global_planner | NavFn |
| TEB 局部规划器 | 差速小车点到点用 MPPI，外面加一层 RotationShimController，目标在侧面、后面时先原地转过去；录好的路径、状态格子规划出来的路径用 Regulated Pure Pursuit |
| SBPL lattice planner | Smac 状态格子规划器 |
| 作者修改的 costmap_2d（KeepOutLayer） | [xju_costmap_plugins](../xju_costmap_plugins/README.md) |

TEB 没有 Jazzy 的版本。跟线单独用一个控制器，是因为覆盖路径相邻两行只隔 0.35 m，MPPI 会提前拐到下一行。状态格子规划器给出的路径在终点附近常常要前后倒几把，MPPI 处理不好，用纯跟踪照着走更稳。
