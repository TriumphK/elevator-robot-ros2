## keep_out_layer（KeepOutLayer 插件）
在代价地图上画虚拟墙和禁行区。

### 运行

```bash
# 终端 1
ros2 launch xju_simu simple_world_launch.py
# 终端 2
ros2 launch xju_pnc nav2_task_launch.py
```

之后都通过服务 `/xju_zone` 操作，全局和局部代价地图会同时更新，RViz 里马上能看到。

### 加一面虚拟墙
给 2 个点：

```bash
ros2 service call /xju_zone xju_interfaces/srv/KeepOutZone \
  "{command: 0, zone: [{header: {frame_id: map}, point: {x: -2.0, y: -1.5}}, {header: {frame_id: map}, point: {x: -2.0, y: 1.5}}]}"
```

### 加一个禁行的多边形
给 3 个以上的点，按顺时针或者逆时针排：

```bash
ros2 service call /xju_zone xju_interfaces/srv/KeepOutZone \
  "{command: 0, zone: [{header: {frame_id: map}, point: {x: -3.0, y: -1.0}}, {header: {frame_id: map}, point: {x: -1.0, y: -1.0}}, {header: {frame_id: map}, point: {x: -1.0, y: 1.0}}, {header: {frame_id: map}, point: {x: -3.0, y: 1.0}}]}"
```

回复里的 `id` 记下来，删除时要用。加上 `cost: 100` 就不是禁行，而是能走但代价高，有别的路时会绕开。

### 在 RViz 里点选

```bash
ros2 service call /xju_zone xju_interfaces/srv/KeepOutZone "{command: 3}"   # 开始
# 点 Publish Point，再点地图，依次点出顶点
ros2 service call /xju_zone xju_interfaces/srv/KeepOutZone "{command: 4}"   # 结束并添加
```

### 删除

```bash
ros2 service call /xju_zone xju_interfaces/srv/KeepOutZone "{command: 1, id: 0}"   # 按 id 删除
ros2 service call /xju_zone xju_interfaces/srv/KeepOutZone "{command: 2}"          # 全部清空
```

### 服务的字段

| 字段 | 说明 |
| --- | --- |
| `command` | 0 添加，1 删除，2 清空，3 开始点选，4 结束点选 |
| `cost` | 0 表示禁行，1-252 表示能走但代价高 |
| `option` | 边缘怎么膨胀：0 用参数里的设置，1 不膨胀，2 只膨胀机器人内切半径，3 正常，4 比正常多扩一圈 |
| `zone` | 顶点。坐标系不是 `map` 时会自动转换 |
| `id` | 删除时用 |

### 加到自己的 Nav2 参数里

```yaml
global_costmap:
  global_costmap:
    ros__parameters:
      plugins: ["static_layer", "obstacle_layer", "inflation_layer", "keep_out_layer"]
      keep_out_layer:
        plugin: "xju_costmap_plugins::KeepOutLayer"
        enabled: true
        fill_zones: false
        inflation_option: 3
        inflation_radius: 0.36
        cost_scaling_factor: 2.61
```

**要放在 `inflation_layer` 后面**：每个区域自己带膨胀，而且高代价区不应该被再膨胀一次。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `enabled` | `true` | 是否启用 |
| `fill_zones` | `true` | 多边形内部是否填满。`false` 时只画边界，小车一样进不去；高代价区总是填满 |
| `inflation_option` | `3` | `option: 0` 时用哪种膨胀 |
| `inflation_radius` | `0.55` | 膨胀半径，m，建议和 `inflation_layer` 相同 |
| `cost_scaling_factor` | `3.0` | 代价随距离下降的快慢，同上 |
| `zone_frame` | `map` | 区域顶点存在哪个坐标系下 |

只用这个插件、不启动 `xju_pnc` 的桥接节点时，两个代价地图各有一个服务，要分别调用：`/global_costmap/keep_out_layer/xju_zone`、`/local_costmap/keep_out_layer/xju_zone`。

### 常见问题
- **区域只在内存里**，重启导航就没有了，需要的话写成脚本，启动后调用一遍
- **小车已经在区域里面**：会规划失败，先删掉区域再把车开出来
- **`Clear Costmap` 不会清掉区域**，这是有意的

### 对应原工程
作者修改的 `costmap_2d` 里的 `plugins/keep_out_layer.cpp`
