## amcl3d
三维粒子滤波定位：在八叉树地图里，用 16 线点云和里程计估计机器人的位置。

移植自 [amcl3d](https://github.com/fada-catec/amcl3d)（FADA-CATEC，Apache-2.0，见本目录的 `LICENSE`），用的是原工程作者修改过的版本。粒子滤波、概率栅格的算法不变，节点部分按 ROS 2 重写。

| 程序 | 作用 | 说明 |
| --- | --- | --- |
| `amcl3d_node` | 三维定位节点 | [说明](doc/amcl3d_node.md) |

平时用 `xju_slam` 的 [localization_3d_launch.py](../xju_slam/doc/localization_3d_launch.md) 启动，地图和参数都配好了。

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to amcl3d
colcon test --packages-select amcl3d && colcon test-result --verbose
```
