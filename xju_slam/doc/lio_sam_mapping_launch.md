## lio_sam_mapping_launch.py
用 LIO-SAM 建三维点云地图，需要 16 线激光和 IMU。

### 先安装
LIO-SAM 没有 Jazzy 的安装包，用它的 `ros2` 分支从源码编译：

```bash
sudo apt install ros-jazzy-gtsam ros-jazzy-perception-pcl ros-jazzy-pcl-msgs
cd ~/ros2_ws/src
git clone -b ros2 https://github.com/TixiaoShan/LIO-SAM.git
# Jazzy 里 Eigen 的 CMake 包名是 Eigen3
sed -i 's/find_package(Eigen REQUIRED)/find_package(Eigen3 REQUIRED)/; s/GTSAM Eigen)/GTSAM Eigen3)/' LIO-SAM/CMakeLists.txt
cd .. && colcon build --packages-select lio_sam --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

LIO-SAM 的说明里只测试到 Humble，按上面的步骤在 Jazzy 上编译、运行过，没有问题。

### 运行

```bash
# 终端 1
ros2 launch xju_simu simple_world_launch.py
# 终端 2
ros2 launch xju_slam lio_sam_mapping_launch.py
# 终端 3，慢一点开，转弯不要太急
ros2 run xju_simu teleop_key
```

保存地图，路径是相对于用户目录的：

```bash
ros2 service call /lio_sam/save_map lio_sam/srv/SaveMap "{resolution: 0.1, destination: /Downloads/my_map/}"
```

**目标文件夹会先被整个删掉再重新建立，不要指向放着别的文件的目录。** `config/lio_sam.yaml` 里 `savePCD` 是 `true`，按 Ctrl-C 退出时也会自动保存一份到 `~/Downloads/LOAM/`，同样会先删掉这个文件夹。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `params_file` | `config/lio_sam.yaml` | LIO-SAM 参数，数值沿用原来的 `lio_config.yaml` |
| `navsat` | `false` | 有 GPS 时设成 `true`，见 [module_navsat_launch.py](module_navsat_launch.md) |
| `rviz` | `true` | 是否打开 RViz，用的是 LIO-SAM 自带的配置 |

### 坐标系

```
map ──(launch)──> lio_odom ──(LIO-SAM)──> lio_base ──(launch)──> lio_lidar
```

仿真里 `odom -> base_link` 已经由 Gazebo 发布，LIO-SAM 用自己的一套名字，两边互不影响。RViz 里看不到小车模型是正常的，看 `lio_base` 的位置就行。

地图的原点是出发时激光所在的位置，比底盘中心靠前 0.1 m。

真车上没有别的里程计、想让 LIO-SAM 来发布 `odom -> base_link` 时：`config/lio_sam.yaml` 里 `odometryFrame` 改成 `odom`，`baselinkFrame` 改成 `base_link`，`lidarFrame` 改成激光自己的坐标系；launch 里 `map_to_odom` 的 `lio_odom` 改成 `odom`，去掉 `base_to_lidar`。

### 正常现象
启动后先静止几秒再开。终端会提示 `Point cloud timestamp not available, deskew function disabled`：仿真的一帧点云是同一时刻采的，不需要去畸变，不用管它。真车上出现这条提示，说明点云里没有 `time` 字段，要换驱动或者改设置。

### 换成自己的激光和 IMU
在 `config/lio_sam.yaml` 里改：
- `pointCloudTopic`、`imuTopic`
- `sensor`、`N_SCAN`、`Horizon_SCAN`：激光型号、线数、一圈的点数
- `extrinsicTrans`、`extrinsicRot`、`extrinsicRPY`：激光到 IMU 的外参。仿真车上两者朝向相同，所以是单位阵
- 四个 IMU 噪声

点云里要有 `ring` 字段，IMU 要能给出姿态（9 轴）。

### 地图怎么用
- 转成二维地图：[octomap_trans_launch.py](octomap_trans_launch.md)
- 直接用点云定位：[lidar_localization_launch.py](lidar_localization_launch.md)

### 对应原工程
`slam/launch/lio_sam_mapping.launch`
