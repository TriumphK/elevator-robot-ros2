## classic_world_to_gz.py
把 Gazebo Classic 的 `.world` 或 `model.sdf` 转成 Gazebo Harmonic 能直接加载的 `.sdf`。`worlds/` 里的 5 个场景就是用它转的，以后有别的 Classic 场景也可以用。

### 运行

```bash
ros2 run xju_simu classic_world_to_gz.py 旧场景.world 新场景.sdf
```

没有 ROS 参数，不需要先启动别的节点。

### 它做了什么
- Classic 加载时会用 `<state>` 里保存的位姿覆盖模型的 `<pose>`，Harmonic 不会，所以先把 `<state>` 里的位姿和缩放写回模型
- Harmonic 不支持 OGRE 材质脚本，换成颜色或者贴图
- `model://` 引用的外部网格换成同尺寸的圆柱或方块
- 加上物理、传感器、IMU 等系统插件，场景名字改成 `default`

材质和网格的对应关系写在脚本开头的 `COLORS`、`TEXTURES`、`MESHES` 里。遇到表里没有的，终端会提示，自己补一行再转。

### 用新场景

```bash
cp 新场景.sdf src/elevator-robot-ros2/xju_simu/worlds/
colcon build --packages-select xju_simu && source install/setup.bash
ros2 launch xju_simu gz_world_launch.py world:=新场景.sdf
```
