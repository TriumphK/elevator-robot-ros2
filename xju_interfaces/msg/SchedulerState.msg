# 所有任务的进度和机器人的电量，给看板用，task_scheduler_node 发布
std_msgs/Header header
string policy                  # 现在用的派活办法：rule 是规则，rl 是强化学习
float32 lift_wait              # 现在等电梯大约要多久 s
ScheduledRobot[] robots
ScheduledTask[] tasks          # 没做完的，加上最近做完的 20 件
