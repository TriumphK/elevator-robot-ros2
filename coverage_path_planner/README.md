## coverage_path_planner
全覆盖路径规划：给一块区域，生成弓字形或者回字形的路径，扫地、巡检、喷涂时用。

| 文件 | 作用 | 说明 |
| --- | --- | --- |
| `path_planning_launch.py` | 启动规划节点 | [说明](doc/path_planning_launch.md) |
| `path_planning_node` | 提供服务 `/xju_zone_path` | [说明](doc/path_planning_launch.md) |

平时由任务状态机调用，用法见 [state_machine_node](../xju_pnc/doc/state_machine_node.md) 里“覆盖一块区域”。

### 编译和测试

```bash
colcon build --packages-up-to coverage_path_planner
colcon test --packages-select coverage_path_planner && colcon test-result --verbose
```

### 算法步骤
1. 按区域最长的一条边把地图转正，减少转弯次数
2. 按行距把区域分成格子，去掉压到障碍物的格子
3. 一行一行走，走到死路时找最近的没走过的格子接着走
4. 用贝塞尔曲线把转弯处连起来，再转回原来的方向
5. 另外沿区域边界生成一条路径，先走边界，再走中间
