## video_recorder_launch.py / video_recorder
把相机画面录成视频。

### 运行

```bash
# 终端 1
ros2 launch xju_simu simple_world_launch.py
# 终端 2
ros2 launch video_recorder video_recorder_launch.py
# 每段 5 分钟，存到指定目录
ros2 launch video_recorder video_recorder_launch.py video_duration:=300 save_dir:=$HOME/Videos/robot
```

按 Ctrl-C 结束，正在录的这一段也会保存好。

直接运行节点：

```bash
ros2 run video_recorder video_recorder --ros-args -p video_duration:=60 -r camera_front/image:=/my_camera/image_raw
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `video_duration` | `30` | 每段视频的时长，s。直接运行节点时默认是 300 |
| `video_fps` | `10.0` | 视频帧率。和相机的帧率一致时画面速度才对 |
| `save_dir` | 空 | 保存目录，留空时是 `~/xju_data/video`，不存在会自动创建 |
| `image_topic` | `/camera_front/image` | 图像话题 |
| `reliable` | `true` | 用 reliable 方式订阅图像，不丢帧。相机驱动按 best effort 发布时要设成 `false`，否则收不到 |

### 话题
- 订阅图像（`sensor_msgs/Image`）和 `/odom`（`nav_msgs/Odometry`，用来显示车速，没有也能录）

### 正常现象
录的时候文件名是 `ongoing.mp4`，一段录完改名为 `video_开始时间.mp4`，终端提示 `Save video to ...`。

### 常见问题
- **一直没有视频文件**：没有收到图像。用 `ros2 topic info -v 图像话题` 看发布端的 Reliability，是 `BEST_EFFORT` 就加上 `reliable:=false`
- **`Open .../ongoing.mp4 failed!`**：目录没有写权限，或者 OpenCV 没有 FFmpeg 支持。Ubuntu 自带的 `libopencv-dev` 是有的
- **硬盘占满**：不会自动删除旧视频，要自己定期清理

### 对应原工程
`tools/video_recorder/launch/video_recorder.launch`、`tools/video_recorder/src/video_recorder.cpp`。原来保存目录固定写在代码里，红蓝颜色是反的，图像尺寸也写死成 1280×720，现在都改掉了。
