## mprim_to_lattice.py
把 SBPL 的运动基元文件（`.mprim`）转成 Nav2 Smac 状态格子规划器用的 `.json`。`config/xjureso005.json` 就是这样从原工程的 `xjureso005.mprim` 转来的，一般不用再运行。

### 运行

```bash
ros2 run xju_pnc mprim_to_lattice.py 输入.mprim 输出.json
```

不是 ROS 节点，没有参数，也不需要先启动别的东西。

### 用新的运动基元
1. 用 SBPL 自带的 Matlab 脚本生成 `.mprim`，分辨率要和代价地图相同（0.05 m）
2. 转换后放进 `config/`
3. 把 `navigation_launch.py` 里的 `xjureso005.json` 改成新文件名，重新编译

### 转换时的处理
- 只保留前进的基元，倒车由规划器的 `allow_reverse_expansion` 自己反向展开
- `.mprim` 把 16 个朝向按 22.5° 等分，但直行的实际方向受栅格限制，是 0°、26.6°、45°、63.4°……，转换时改用实际方向，直线才走得直

现在这份基元有 64 条、16 个朝向，最小转弯半径 0.79 m。
