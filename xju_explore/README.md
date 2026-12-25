## xju_explore
自主探索建图：小车自己开到没去过的地方，边走边建图，直到没有新的边界。

| 文件 | 作用 | 说明 |
| --- | --- | --- |
| `explore_launch.py` | 建图 + 导航 + 探索 | [说明](doc/explore_launch.md) |
| `explore_node` | 只有探索节点 | [说明](doc/explore_node.md) |

### 编译和测试

```bash
colcon build --packages-up-to xju_explore
colcon test --packages-select xju_explore && colcon test-result --verbose
```

### 怎么决定下一个目标
地图上“走得到的空地”和“还不知道的地方”之间的分界线叫边界。每次在地图里找出所有够长的边界，挑一条最近的，开到它跟前看一看；地图更新以后再找，直到没有新边界。
