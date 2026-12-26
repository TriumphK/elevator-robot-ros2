## xju_orb_rgbd_launch.py
用 ORB-SLAM3 做 RGB-D 视觉 SLAM，代替原来的 `orb_slam2_ros`。

### 先安装
和单目用的是同一套程序，按 [xju_orb_mono_launch.py](xju_orb_mono_launch.md#先安装) 里的步骤编译一次，两个都能用。

### 运行

```bash
# 终端 1
ros2 launch xju_simu vslam_world_launch.py
# 终端 2，词典在 ORB-SLAM3 源码的 Vocabulary 目录下
ros2 launch xju_slam xju_orb_rgbd_launch.py vocabulary:=$HOME/ORB_SLAM3/Vocabulary/ORBvoc.txt
# 终端 3
ros2 run xju_simu teleop_key
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `vocabulary` | 无，必须给 | `ORBvoc.txt` 的完整路径 |
| `settings` | `config/orb_rgbd.yaml` | 相机参数和特征点参数 |
| `image_topic` | `/camera_front/image` | 图像话题 |
| `depth_topic` | `/camera_front/depth/image` | 深度图话题 |

### 话题

| 话题 | 类型 | 方向 |
| --- | --- | --- |
| `/camera_front/image` | `sensor_msgs/Image` | 订阅，彩色图 |
| `/camera_front/depth/image` | `sensor_msgs/Image` | 订阅，深度图，单位 m |

结果显示在 ORB-SLAM3 自己的窗口里，这个封装不发布位姿话题和 TF。按 Ctrl-C 结束后，关键帧的轨迹存在当前目录的 `KeyFrameTrajectory.txt` 里（TUM 格式：时间、位置、四元数），等几秒让它写完。

### 正常现象
加载词典要十几秒，然后弹出两个窗口：一个是图像和特征点，一个是地图点和相机轨迹。有深度，第一帧就能初始化。

### 换成自己的相机
复制一份 `config/orb_rgbd.yaml`，改 `Camera.fx`、`fy`、`cx`、`cy`、畸变参数、图像尺寸和帧率，以及深度图的单位 `DepthMapFactor`（深度单位是 mm 的相机写 1000），再用 `settings:=` 指定。仿真相机的焦距由视场角算出：640 / tan(1.2386 / 2) = 897.8。

### 对应原工程
`slam/launch/xju_orb_rgbd.launch`
