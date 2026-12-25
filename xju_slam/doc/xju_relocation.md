## xju_relocation
重定位：给一个大致位姿，用当前这帧激光在附近搜索和地图最吻合的位姿，再交给 AMCL。`localization_launch.py`、`localization_3d_launch.py` 已经启动它。

### 使用
RViz 里点 2D Pose Estimate，在小车的大概位置按住鼠标，朝车头方向拖一下。或者用命令行：

```bash
ros2 topic pub --once /initialpose_ori geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 1.0, y: 0.5}, orientation: {w: 1.0}}}}"
```

单独运行：

```bash
ros2 run xju_slam xju_relocation --ros-args -p use_sim_time:=true
```

### 话题

| 话题 | 类型 | 方向 |
| --- | --- | --- |
| `/initialpose_ori` | `geometry_msgs/PoseWithCovarianceStamped` | 订阅，大致位姿 |
| `/map`、`/scan` | | 订阅 |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | 发布，匹配后的位姿，AMCL 订阅它 |

激光装在车上的位置从 TF（`base_link -> laser_link`）读，换车不用改代码。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `base_frame` | `base_link` | 车体坐标系 |
| `dist_range` | `2.0` | 搜索范围的边长，m，即给的位置前后左右各 1 m |
| `angle_range` | `60.0` | 搜索的角度范围，度，即左右各 30° |
| `dist_reso` | `0.05` | 位置步长，m，和地图分辨率一致 |
| `angle_reso` | `1.0` | 角度步长，度 |

搜索一次不到 0.1 s。范围放大一倍，时间变成 8 倍左右。

### 正常现象

```
[xju_relocation]: Receive original initial pose [3.200, 5.200, 1.200].
[xju_relocation]: Get new best pose [4.000, 6.050, 1.567], score 126 / 139, time 0.073 s.
```

`score` 是落在墙上的激光点数。超过一半通常就是对的；只有两三成说明给的位姿差得太远，或者地图和现场不一致。

### 常见问题
- **提示 `No map, scan or laser tf yet`**：缺数据时把你给的位姿原样转发，不会卡住
- **对到了另一个房间**：相似的房间分不出来，把位置给准一点
- **`/initialpose` 没有反应**：RViz 的工具要发到 `/initialpose_ori`，本仓库的 rviz 配置已经设好；自己新建的配置默认是 `/initialpose`，会跳过匹配直接给 AMCL

### 对应原工程
`slam/node/relocation.cpp`。原来激光的安装位置固定写成 0.29 m，且没有匹配上时会发出没有赋值的位姿，现在都改掉了。
