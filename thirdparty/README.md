## thirdparty
别人的功能包，原样放进来，没有改动。ROS 2 Jazzy 的安装源里没有它们，要和本仓库一起编译，`colcon build` 会自动编译。

| 目录 | 来源 | 版本 | 许可 | 谁在用 |
| --- | --- | --- | --- | --- |
| `teb_local_planner` | [rst-tu-dortmund/teb_local_planner](https://github.com/rst-tu-dortmund/teb_local_planner)，`ros2-master` 分支 | `e4562a6`，2024-11-10 | BSD | [xju_pnc](../xju_pnc/README.md) 的局部规划 |
| `costmap_converter` | [rst-tu-dortmund/costmap_converter](https://github.com/rst-tu-dortmund/costmap_converter)，`ros2` 分支 | `b8a8179`，2026-07-24 | BSD | `teb_local_planner` 编译时要用 |

只去掉了自动测试用的 `.travis.yml`、`.gitlab-ci.yml`。想更新时，把上面仓库里同名的目录整个换掉就行。
