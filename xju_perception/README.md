## xju_perception
感知功能包：16 线激光点云的地面分割、聚类、多目标跟踪，以及二维码识别。

| 文件 | 作用 | 说明 |
| --- | --- | --- |
| `perception_launch.py` | 通用感知：地面分割 + 聚类 + 跟踪 | [说明](doc/perception_launch.md) |
| `people_tracking_launch.py` | 三维定位 + 感知，只保留人大小的物体 | [说明](doc/people_tracking_launch.md) |
| `xju_bundle_launch.py` | 识别 AprilTag 二维码，给二维码停靠用 | [说明](doc/xju_bundle_launch.md) |
| `perception_node` | 感知节点 | [说明](doc/perception_node.md) |

### 编译和测试

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to xju_perception
colcon test --packages-select xju_perception && colcon test-result --verbose
```

### 替换过的功能包

| 原来 | 现在 | 原因 |
| --- | --- | --- |
| ar_track_alvar | apriltag_ros | 前者没有 ROS 2 版本。码也换成了 AprilTag 36h11，编号不变 |
| hdl_people_tracking | `perception_node` 加尺寸限制 | 只有 ROS 1 版本 |
