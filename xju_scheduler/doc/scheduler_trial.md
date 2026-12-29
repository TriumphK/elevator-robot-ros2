## scheduler_trial.py
调度自动测试：在 Gazebo 的五层楼里，一台机器人按调度的安排干活、充电，最后列一张表。

### 运行

```bash
ros2 launch xju_simu elevator_world_launch.py gui:=false scene:=empty
ros2 launch xju_elevator elevator_launch.py rviz:=false
ros2 launch xju_scheduler scheduler_launch.py sim_battery:=true battery_faster:=20.0
ros2 run xju_scheduler scheduler_trial.py
```

试强化学习的调度，把第三条换成 `xju_rl_scheduler` 的 `rl_scheduler_launch.py`，后面的参数一样。

一共 5 件任务，仿真里大约 25 min。全部通过时退出码是 0。

### 检查什么
- 5 件都准时做完，做完时确实在要去的那一层
- 第三个提出来的急件，排到第二个做
- 没有活以后自己回到充电桩，充上电。规则法马上就去，强化学习会等到电量低一些
- 充电时又来了一件，也做完了
- 电量没有低过 10%
