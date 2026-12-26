## 和 xju-robot 的对应关系

### launch 文件

| xju-robot | 现在 |
| --- | --- |
| `simu/launch/simple_world.launch` | [xju_simu simple_world_launch.py](../xju_simu/doc/simple_world_launch.md) |
| `simu/launch/apartment.launch` | [xju_simu apartment_launch.py](../xju_simu/doc/apartment_launch.md) |
| `simu/launch/bigscene.launch` | [xju_simu bigscene_launch.py](../xju_simu/doc/bigscene_launch.md) |
| `simu/launch/traffic_world.launch` | [xju_simu traffic_world_launch.py](../xju_simu/doc/traffic_world_launch.md) |
| `simu/launch/vslam_world.launch` | [xju_simu vslam_world_launch.py](../xju_simu/doc/vslam_world_launch.md) |
| `simu/launch/ackermann.launch` | [xju_simu ackermann_launch.py](../xju_simu/doc/ackermann_launch.md) |
| `simu/launch/ackermann_control.launch` | [xju_simu ackermann_control_launch.py](../xju_simu/doc/ackermann_control_launch.md) |
| `simu/launch/ackermann_teleop.launch` | [xju_simu ackermann_teleop_launch.py](../xju_simu/doc/ackermann_teleop_launch.md) |
| `simu/launch/tricycle.launch` | [xju_simu tricycle_launch.py](../xju_simu/doc/tricycle_launch.md) |
| `simu/launch/tricycle_control.launch` | [xju_simu tricycle_control_launch.py](../xju_simu/doc/tricycle_control_launch.md) |
| `slam/launch/mapping.launch` | [xju_slam mapping_launch.py](../xju_slam/doc/mapping_launch.md) |
| `slam/launch/carto.launch` | [xju_slam carto_launch.py](../xju_slam/doc/carto_launch.md) |
| `slam/launch/localization.launch` | [xju_slam localization_launch.py](../xju_slam/doc/localization_launch.md) |
| `slam/launch/amcl_diff.launch` | [xju_slam amcl_diff_launch.py](../xju_slam/doc/amcl_diff_launch.md) |
| `slam/launch/3dlocalization.launch` | [xju_slam localization_3d_launch.py](../xju_slam/doc/localization_3d_launch.md) |
| `slam/launch/amcl3d.launch` | [xju_slam amcl3d_launch.py](../xju_slam/doc/amcl3d_launch.md) |
| `slam/launch/hdl_localization.launch`、`hdl_global_localization.launch` | [xju_slam lidar_localization_launch.py](../xju_slam/doc/lidar_localization_launch.md) |
| `slam/launch/lio_sam_mapping.launch` | [xju_slam lio_sam_mapping_launch.py](../xju_slam/doc/lio_sam_mapping_launch.md) |
| `slam/launch/module_navsat.launch` | [xju_slam module_navsat_launch.py](../xju_slam/doc/module_navsat_launch.md) |
| `slam/launch/octomap_trans.launch` | [xju_slam octomap_trans_launch.py](../xju_slam/doc/octomap_trans_launch.md) |
| `slam/launch/xju_orb_mono.launch` | [xju_slam xju_orb_mono_launch.py](../xju_slam/doc/xju_orb_mono_launch.md) |
| `slam/launch/xju_orb_rgbd.launch` | [xju_slam xju_orb_rgbd_launch.py](../xju_slam/doc/xju_orb_rgbd_launch.md) |
| `slam/launch/xju_rtabmap.launch` | [xju_slam xju_rtabmap_launch.py](../xju_slam/doc/xju_rtabmap_launch.md) |
| `pnc/launch/move_base.launch` | [xju_pnc nav2_launch.py](../xju_pnc/doc/nav2_launch.md) |
| `pnc/launch/move_base_flex.launch` | [xju_pnc nav2_task_launch.py](../xju_pnc/doc/nav2_task_launch.md) |
| `pnc/launch/mbf_sbpl.launch` | [xju_pnc nav2_lattice_launch.py](../xju_pnc/doc/nav2_lattice_launch.md) |
| `pnc/launch/mbf_ackermann.launch` | [xju_pnc nav2_ackermann_launch.py](../xju_pnc/doc/nav2_ackermann_launch.md) |
| `pnc/launch/mbf_tricycle.launch` | [xju_pnc nav2_tricycle_launch.py](../xju_pnc/doc/nav2_tricycle_launch.md) |
| `coverage_path_planner/launch/path_planning.launch` | [coverage_path_planner path_planning_launch.py](../coverage_path_planner/doc/path_planning_launch.md) |
| `explore/launch/explore.launch` | [xju_explore explore_launch.py](../xju_explore/doc/explore_launch.md) |
| `perception/launch/hdl_people_tracking.launch` | [xju_perception people_tracking_launch.py](../xju_perception/doc/people_tracking_launch.md) |
| `perception/launch/xju_bundle.launch` | [xju_perception xju_bundle_launch.py](../xju_perception/doc/xju_bundle_launch.md) |
| `tools/video_recorder/launch/video_recorder.launch` | [video_recorder video_recorder_launch.py](../video_recorder/doc/video_recorder_launch.md) |

`pnc/rviz/pnc.rviz` 原来也没有 launch 用到，没有移植。

新增的 launch：`gz_world`、`map_server`、`navigation` 是几个文件共用的部分；`perception`、`dynamic_objects` 原来只能 `rosrun`。

### 节点

| xju-robot | 现在 |
| --- | --- |
| `xju_simu/xju_bridge_node` | `xju_simu/xju_bridge_node` |
| `xju_simu/teleop_key` | `xju_simu/teleop_key` |
| `xju_simu/transform.py` | `xju_simu/twist_to_ackermann` |
| `xju_simu/servo_commands.py` | `xju_simu/servo_commands` |
| `xju_simu/gazebo_odometry.py` | 不需要了，由 Gazebo 的 `OdometryPublisher` 插件代替 |
| `xju_slam/xju_relocation`、`rotate_map` | 同名 |
| `xju_pnc/xju_state_machine` | `xju_pnc/state_machine_node` |
| `xju_pnc/xju_mbf_bridge` | `xju_pnc/nav2_bridge_node` |
| `xju_pnc/xju_wall_follow` | `xju_pnc/wall_follow_node` |
| `xju_pnc/xju_doc_node` | `xju_pnc/dynamic_objects_control_node` |
| `xju_explore/xju_explore` | `xju_explore/explore_node` |
| `xju_perception/xju_perception` | `xju_perception/perception_node` |

### 用到的第三方功能包

| 原来 | 现在 | 原因 |
| --- | --- | --- |
| Gazebo Classic | Gazebo Harmonic | Classic 在 2025 年 1 月停止维护，Jazzy 也不支持 |
| gmapping | slam_toolbox | 没有 ROS 2 版本 |
| move_base、move_base_flex | Nav2 | 同上 |
| teb_local_planner、costmap_converter | Nav2 MPPI（差速小车点到点）、Regulated Pure Pursuit（录好的路径，状态格子规划出来的路径） | 没有 Jazzy 版本 |
| sbpl_lattice_planner | Nav2 Smac 状态格子规划器 | 没有 ROS 2 版本，运动基元转换后沿用 |
| hdl_localization、hdl_global_localization | lidar_localization_ros2 | 同上 |
| hdl_people_tracking | `perception_node` 加尺寸限制 | 同上 |
| ar_track_alvar | apriltag_ros | 没有 ROS 2 版本，二维码换成 AprilTag，编号不变 |
| orb_slam2_ros | ORB_SLAM3_ROS2 | 原仓库已经不在 |
| ros_control | ros2_control、gz_ros2_control | |
| amcl、cartographer、octomap_server、robot_localization、rtabmap、LIO-SAM | 各自的 ROS 2 版本 | |

### 话题和服务的变化

| 原来 | 现在 |
| --- | --- |
| `/move_base_simple/goal` | `/goal_pose`，旧话题仍然可用，由 `nav2_bridge_node` 转发 |
| `/xju_task`、`/xju_zone`、`/xju_zone_path` | 名字不变，常量的数值不变 |
| 探索的暂停、继续、取消只有 C++ 函数，外面调不到 | 服务 `/explore_node/pause`、`resume`、`cancel` |

录好的路径文件、车道文件格式不变，可以直接拿来用。

## 改掉的问题
移植时发现原代码里有一些问题，顺手改了。

**仿真**
- 轮子加速度固定按 0.2 s 计算，和里程计的实际频率不一致
- 阿克曼小车两个前轮转角相同、两个后轮速度相同，转弯时轮子互相拖着滑

**建图和定位**
- `xju_relocation` 把激光安装位置写死成 0.29 m；没有匹配上时会发出没有赋值的位姿
- `rotate_map` 输出的地图上下颠倒；遇到两面差不多长的墙时，方向来回跳
- AMCL 的里程计噪声设得太大，在长走廊里沿走廊方向的误差会到 1.5 m
- `amcl3d` 启动时要花几十秒到十几分钟计算概率栅格，再存成几百 MB 的 `.grid` 文件，换了地图还会用到旧的。现在 0.5 到 2 s 算完，不存文件
- `amcl3d` 重采样时下标越界；权重全为 0 时位置跳到地图原点；给初始位姿时没有考虑里程计已经走过的距离

**导航和任务**
- 沿车道规划时，角度算式里两项写成了同一个点；代价相同的节点会互相覆盖，可能漏掉最短的路
- 路径上没有能走的点时发现不了，会读到没有赋值的下标
- 二维码停靠会阻塞整个节点，超时以后也停不下来
- `wall_follow` 没有收到激光时也会往前开
- 三轮车没有二维激光，代价地图却只订阅 `/scan`，看不到地图上没有的障碍物
- 首尾相接的路径，一出发就被判断成已经到达。现在分段发给 Nav2

**覆盖规划**
- 格子中间有障碍物时，路径点会落在障碍物里。720 块随机区域里，原来 0.05% 到 0.7% 的点压到障碍物，现在是 0
- 起点差一行；最后不满一格的一列按行数计算；边界往里收的部分没有效果

**探索**
- 注释写的是先去近的边界，实际去的是最远的；直的边界经常漏掉

**感知**
- 第一帧有好几个目标时只记住一个；个别顶点越界；没有减去小车自己的速度，静止的墙也在“动”

**录像**
- 保存目录写死；红蓝颜色反了；图像尺寸写死成 1280×720
