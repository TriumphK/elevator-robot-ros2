## xju_costmap_plugins
Nav2 代价地图插件。现在有一个 `KeepOutLayer`：随时添加、删除虚拟墙和禁行区，不用改地图，也不用重启。

这个包没有可执行程序，也没有 launch，由代价地图加载。`xju_pnc` 的参数里已经配好，启动 [nav2_task_launch.py](../xju_pnc/doc/nav2_task_launch.md) 就能用。

- [keep_out_layer 的用法和参数](doc/keep_out_layer.md)

### 编译和测试

```bash
colcon build --packages-up-to xju_costmap_plugins
colcon test --packages-select xju_costmap_plugins && colcon test-result --verbose
```

### 和 Nav2 自带的 KeepoutFilter 有什么区别
KeepoutFilter 要先画好一张掩膜地图，由 map_server 发布，适合固定不变的区域。这里的图层通过服务一次加一个区域，适合运行中临时增减，也可以把区域设成“能走但是代价高”。
