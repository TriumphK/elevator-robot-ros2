## map_server_launch.py
发布一张静态地图。定位相关的 launch 都包含了它，一般不用单独运行。

### 运行

```bash
ros2 launch xju_slam map_server_launch.py map:=apartment.yaml
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |
| `map` | `simple.yaml` | `xju_slam/map` 目录下的文件名，或者完整路径 |

### 启动的节点
- `map_server`：发布 `/map`
- `lifecycle_manager_map`：`map_server` 是生命周期节点，由它负责配置和激活

### 正常现象
终端出现 `Managed nodes are active`。地图只发一次，后启动的节点也能收到（QoS 是 transient local），用命令行查看时要写明：

```bash
ros2 topic echo /map --once --qos-durability transient_local --field info
```

### 不重启换地图

```bash
ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap "{map_url: /完整路径/apartment.yaml}"
```

跨楼层切换地图用的就是这个服务。

### 常见问题
- **`Failed to change state`**：地图文件路径不对，或者 yaml 里的 `image` 找不到

### 对应原工程
原来写在 `localization.launch` 里的 `map_server` 节点
