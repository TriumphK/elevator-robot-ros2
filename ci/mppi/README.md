# 本机闭环：只试控制器

真的 Nav2 控制器（MPPI、RotationShim、xju_pnc 的 EitherEndController）、真的 NavFn 和膨胀层，加一个二维的电梯和几个站着的人。不用 Gazebo，一趟不到 1 s，用来挑控制器参数。挑好了再到 Gazebo 里跑。

- `main.cpp`：闭环。场面用环境变量 `SCENE` 选：`between`（两边和门边都站着人）、`doorside`、`rider`、`crowd`、`empty`。`LOC` 是定位误差的倍数，1 是 2 cm、1.4°，Gazebo 里大约 1.3。`BAD=1` 时把不顺利的那几趟画出来
- `run.sh <back|front> <趟数> <种子>`：跑一批，`back` 用 `CabinPath`，`front` 用 `FollowPath`。环境变量 `NAV="参数=值;..."` 临时改这两个的参数，`OUT=1` 改成从停车位往外走，`QUICK=秒` 这么久没有往前走就清一次代价地图、控制器重新开始
- `var.sh <back|front> <趟数> <名字>...`：几种参数比一比，参数写在脚本里
- `mk.sh`：编译。用的是从源码编的 ROS 2 Jazzy 和 Nav2 的源码，路径要改成自己的
- `stub/`：代替 lifecycle、pluginlib、Costmap2DROS、画轨迹的那几个头文件，只留用得到的

要注意：

- 不能加 `-ffast-math`。这样编出来 xsimd 的 cos 有时符号是反的，车会往反方向走。Nav2 官方的安装包没有这个问题
- 这里没有 Nav2 的恢复行为。车体刚好压在障碍的格子上时，会一直停着；Gazebo 里清一次代价地图就能走
- 人站着不动，不会让路

2026-12-30 用它挑了 `elevator_nav.yaml` 里 `CabinPath` 的四个参数。
