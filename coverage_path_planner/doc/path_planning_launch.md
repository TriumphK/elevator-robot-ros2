## path_planning_launch.py / path_planning_node
覆盖路径规划节点。`nav2_task_launch.py` 等已经包含它，单独运行一般是为了调试。

### 运行前
有全局代价地图 `/global_costmap/costmap`，即 Nav2 已经启动。

### 运行

```bash
ros2 launch coverage_path_planner path_planning_launch.py
# 行距改成 10 格，即 0.5 m
ros2 launch coverage_path_planner path_planning_launch.py size_of_cell:=10
```

直接运行节点：

```bash
ros2 run coverage_path_planner path_planning_node --ros-args -p use_sim_time:=true -p size_of_cell:=10
```

### launch 的参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `size_of_cell` | `7` | 行距，单位是格。地图分辨率 0.05 m 时，7 格是 0.35 m，按清扫宽度改 |
| `free_threshold` | `75` | 代价不超过它的格子才能走，0-254。越小离障碍物越远 |
| `debug_path` | 空 | 中间结果的保存前缀，例如 `/tmp/clean_path_`，会存成几张图片 |

节点还有一个 launch 里没有列出的参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `border_cost` | `253` | 边界路径往里收，直到代价低于它 |

### 服务和话题

| 名字 | 类型 | 方向 |
| --- | --- | --- |
| `/xju_zone_path` | `xju_interfaces/srv/GetPathInZone` | 提供 |
| `/coverage_path` | `nav_msgs/Path` | 发布，最近一次的规划结果 |
| `/global_costmap/costmap`、`_updates` | | 订阅 |

### 直接调用服务
`type` 为 0 是弓字形，1 是回字形。区域按顺序给顶点：

```bash
ros2 service call /xju_zone_path xju_interfaces/srv/GetPathInZone \
  "{type: 0, zone: {header: {frame_id: map}, poses: [
    {pose: {position: {x: -5.0, y: -2.5}}}, {pose: {position: {x: -2.0, y: -2.5}}},
    {pose: {position: {x: -2.0, y: 0.0}}}, {pose: {position: {x: -5.0, y: 0.0}}}]}}"
```

回复里的 `coverage_paths` 第一条是边界，后面是中间的部分。在 RViz 里添加 Path 显示 `/coverage_path`。

### 正常现象

```
Zone has 63 free cells.
Generate 2 paths.
Plan 2 paths in 0.067 s.
```

### 常见问题
- **`success: false`**：区域太小，或者里面没有能走的格子。先把 `size_of_cell` 调小试试
- **边角扫不到**：离障碍物太近的格子会去掉，把 `free_threshold` 调大一些

### 对应原工程
`coverage_path_planner/launch/path_planning.launch`、`coverage_path_planner/node/PathPlanningNode.cpp`
