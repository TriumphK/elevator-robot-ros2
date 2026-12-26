## nav2_launch.py
差速小车点到点导航：定位 + Nav2 + RViz，不带任务状态机。

### 运行

```bash
# 终端 1
ros2 launch xju_simu simple_world_launch.py
# 终端 2
ros2 launch xju_pnc nav2_launch.py
```

在 RViz 里点 2D Goal Pose，在地图上按住鼠标拖出朝向，小车就会过去。也可以用命令行：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 4.0, y: 6.0}, orientation: {w: 1.0}}}}"
```

换场景：

```bash
ros2 launch xju_simu apartment_launch.py
ros2 launch xju_pnc nav2_launch.py map:=apartment.yaml
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `map` | `simple.yaml` | `xju_slam/map` 目录下的文件名，或者完整路径 |
| `rviz` | `true` | 是否打开 RViz |

速度、膨胀半径等在 `config/nav2.yaml`，见 [navigation_launch.py](navigation_launch.md)。

### 正常现象
终端先后出现三次 `Managed nodes are active`（地图、AMCL、导航），之后就能发目标。第一次启动大约要 5 到 10 s。

### 常见问题
- **发了目标不动**：先看激光和墙有没有重合，没重合就用 2D Pose Estimate 重新定位
- **启动后一直没有出现 `lifecycle_manager_navigation` 的 `Managed nodes are active`**：停在 `Activating ...` 不动，或者报 `async_send_request failed`，见根目录 README 的[常见问题](../../README.md#常见问题)，关掉重新启动就好
- **`Failed to change state`，后面不是 `async_send_request failed`**：某个节点配置失败，往上翻第一条 ERROR
- **`Control loop missed its desired rate`**：电脑算不过来，把 `config/nav2.yaml` 里 `FollowPath` 的 `batch_size` 从 1000 降到 500

### 对应原工程
`pnc/launch/move_base.launch`
