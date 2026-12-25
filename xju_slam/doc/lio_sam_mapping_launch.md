## lio_sam_mapping_launch.py
用 LIO-SAM 建三维点云地图，需要 16 线激光和 IMU。

### 先安装
LIO-SAM 没有 Jazzy 的安装包，用它的 `ros2` 分支从源码编译：

```bash
sudo apt install ros-jazzy-gtsam ros-jazzy-perception-pcl ros-jazzy-pcl-msgs
cd ~/ros2_ws/src
git clone -b ros2 https://github.com/TixiaoShan/LIO-SAM.git
cd .. && colcon build --packages-select lio_sam --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

它的说明里测试到 Humble 为止，在 Jazzy 上编译如果报错，多半是 GTSAM 版本的问题。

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
