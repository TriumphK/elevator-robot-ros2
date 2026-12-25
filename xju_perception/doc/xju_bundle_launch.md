## xju_bundle_launch.py
识别 AprilTag 二维码，发布二维码相对相机的位置，给任务状态机的二维码停靠用。

### 运行前

```bash
sudo apt install ros-jazzy-apriltag-ros
```

### 运行

```bash
# 终端 1
ros2 launch xju_simu simple_world_launch.py
# 终端 2
ros2 launch xju_pnc nav2_task_launch.py
# 终端 3
ros2 launch xju_perception xju_bundle_launch.py
```

二维码板贴在右上房间的北墙上，地图坐标 (8.0, 9.47)，离地 0.5 m。先把小车开到它前面 1 到 2 m，朝北：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 8.0, y: 7.9}, orientation: {z: 0.7071, w: 0.7071}}}}"
# 看识别结果
ros2 topic echo /detections --once
ros2 run tf2_ros tf2_echo map ar_marker_8
# 停靠
ros2 service call /xju_task xju_interfaces/srv/XjuTask "{type: 3}"
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `image_topic` | `/camera_front/image` | 图像话题 |
| `info_topic` | `/camera_front/camera_info` | 相机内参话题 |

### 话题
- 发布 `/detections`（`apriltag_msgs/AprilTagDetectionArray`）
- 发布 TF：`camera_front_link -> ar_marker_8`、`ar_marker_9`、`ar_marker_10`

### 换成自己的二维码
改 `config/apriltag.yaml`：`family` 是码的种类，`size` 是黑色外框的边长（m），`tag.ids`、`tag.frames`、`tag.sizes` 一一对应。边长不对，算出来的距离就会成比例地偏。

### 常见问题
- **没有检测结果**：码只有 4.4 cm，离远了认不出来；也要保证相机画面里没有被裁掉
- **提示图像和内参没有同步**：两个话题的时间戳要一致

### 对应原工程
`perception/launch/xju_bundle.launch`。原来用 `ar_track_alvar` 识别三个码组成的一组，这里三个码分别识别，状态机用编号 8 的那个。
