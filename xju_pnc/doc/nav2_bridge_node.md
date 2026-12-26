## nav2_bridge_node
导航桥接，做三件事：
- 提供服务 `/xju_zone`，把禁行区请求同时转给全局和局部代价地图里的 `keep_out_layer`，两边的区域保持一致
- 把 ROS 1 时用的目标点话题 `/move_base_simple/goal` 转发到 `/goal_pose`，以前的上位机程序不用改
- 重新定位（收到 `/initialpose`）1 s 以后清空两个代价地图。定位不对时，墙会被标到错误的位置上，不清掉会一直把路堵着。虚拟墙、禁行区不受影响

`nav2_task_launch.py` 等已经启动它。

### 运行

```bash
ros2 run xju_pnc nav2_bridge_node --ros-args -p use_sim_time:=true
```

没有自己的参数。

### 服务和话题

| 名字 | 类型 | 方向 |
| --- | --- | --- |
| `/xju_zone` | `xju_interfaces/srv/KeepOutZone` | 提供 |
| `/global_costmap/keep_out_layer/xju_zone`、`/local_costmap/keep_out_layer/xju_zone` | 同上 | 调用 |
| `/move_base_simple/goal` | `geometry_msgs/PoseStamped` | 订阅 |
| `/goal_pose` | `geometry_msgs/PoseStamped` | 发布 |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | 订阅 |
| `/global_costmap/clear_entirely_global_costmap`、`/local_costmap/clear_entirely_local_costmap` | `nav2_msgs/srv/ClearEntireCostmap` | 调用 |

`/xju_zone` 的用法见 [keep_out_layer](../../xju_costmap_plugins/doc/keep_out_layer.md)。

### 常见问题
- **回复 `Global costmap has no response`**：Nav2 还没激活，或者代价地图的 `plugins` 里没有 `keep_out_layer`

### 对应原工程
`pnc/node/mbf_bridge_node.cpp`
