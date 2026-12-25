## xju_slam
建图和定位功能包。二维、三维、视觉各有几种方案，算法本身用现成的 ROS 2 功能包，这里放启动文件、参数、地图，以及自己写的重定位和地图摆正两个节点。

### 建图

| launch | 用什么算法 | 说明 |
| --- | --- | --- |
| `mapping_launch.py` | slam_toolbox，二维激光 | [说明](doc/mapping_launch.md) |
| `carto_launch.py` | Cartographer，二维激光，建好后自动摆正 | [说明](doc/carto_launch.md) |
| `lio_sam_mapping_launch.py` | LIO-SAM，16 线激光 + IMU | [说明](doc/lio_sam_mapping_launch.md) |
| `octomap_trans_launch.py` | 三维点云地图转成二维栅格地图 | [说明](doc/octomap_trans_launch.md) |
| `xju_orb_mono_launch.py` | ORB-SLAM3 单目 | [说明](doc/xju_orb_mono_launch.md) |
| `xju_orb_rgbd_launch.py` | ORB-SLAM3 RGB-D | [说明](doc/xju_orb_rgbd_launch.md) |
| `xju_rtabmap_launch.py` | RTAB-Map，RGB-D + 二维激光，也能定位 | [说明](doc/xju_rtabmap_launch.md) |

### 定位

| launch | 作用 | 说明 |
| --- | --- | --- |
| `localization_launch.py` | 二维定位：地图 + 重定位 + AMCL | [说明](doc/localization_launch.md) |
| `localization_3d_launch.py` | 三维定位：地图 + 重定位 + AMCL3D | [说明](doc/localization_3d_launch.md) |
| `lidar_localization_launch.py` | 点云地图里用 NDT 定位 | [说明](doc/lidar_localization_launch.md) |
| `map_server_launch.py` | 只发布静态地图 | [说明](doc/map_server_launch.md) |
| `amcl_diff_launch.py` | 只启动 AMCL | [说明](doc/amcl_diff_launch.md) |
| `amcl3d_launch.py` | 只启动 AMCL3D | [说明](doc/amcl3d_launch.md) |
| `module_navsat_launch.py` | GPS 融合，给 LIO-SAM 用 | [说明](doc/module_navsat_launch.md) |

### 可执行程序

| 程序 | 作用 | 说明 |
| --- | --- | --- |
| `xju_relocation` | 给一个大致位姿，用激光匹配出准确位姿 | [说明](doc/xju_relocation.md) |
| `rotate_map` | 把 Cartographer 的地图转到墙是水平的 | [说明](doc/rotate_map.md) |

### 地图

| 文件 | 对应场景 | 用途 |
| --- | --- | --- |
| `simple.yaml` | `simple_world_launch.py` | 二维定位、导航 |
| `apartment.yaml` | `apartment_launch.py` | 二维定位、导航 |
| `complex.yaml` | `bigscene_launch.py` | 二维定位、导航 |
| `traffic.yaml`、`traffic_traffic_route.txt` | `traffic_world_launch.py` | 导航和车道 |
| `3dsimple.yaml`、`simple.bt`、`3dsimple.pcd` | `simple_world_launch.py` | 三维定位，分别是投影地图、八叉树、点云 |
| `3dcomplex.yaml`、`complex.bt` | `bigscene_launch.py` | 三维定位 |
| `apartment.bt` | `apartment_launch.py` | 三维定位 |

`path/` 里是在 `simple` 地图上录好的 4 条示教路径，用法见[任务状态机](../xju_pnc/doc/state_machine_node.md)。

### 编译

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to xju_slam
source install/setup.bash
```

`rosdep` 会装好 slam_toolbox、Cartographer、octomap_server、robot_localization、RTAB-Map、Nav2。LIO-SAM、ORB-SLAM3、lidar_localization_ros2 没有 Jazzy 的安装包，要用到时按各自的说明单独编译，不影响其他部分。

### 替换过的功能包

| 原来 | 现在 | 原因 |
| --- | --- | --- |
| gmapping | slam_toolbox | gmapping 没有 ROS 2 版本 |
| hdl_localization、hdl_global_localization | lidar_localization_ros2 | 原来两个只有 ROS 1 版本 |
| orb_slam2_ros | ORB_SLAM3_ROS2 | 原仓库已经不在了 |
| amcl | nav2_amcl | 参数一一对应，噪声和粒子数调过，见[说明](doc/amcl_diff_launch.md) |
