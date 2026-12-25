## video_recorder
行车记录仪：把相机画面录成 mp4，画面上叠加时间和车速，按固定时长分段保存。

| 文件 | 作用 | 说明 |
| --- | --- | --- |
| `video_recorder_launch.py` | 启动录像节点 | [说明](doc/video_recorder_launch.md) |
| `video_recorder` | 录像节点 | [说明](doc/video_recorder_launch.md) |

```bash
colcon build --packages-select video_recorder
source install/setup.bash
```
