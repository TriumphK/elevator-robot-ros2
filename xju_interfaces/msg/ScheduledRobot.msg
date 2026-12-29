# 调度里的一台机器人，task_scheduler_node 发布

# status 的取值
uint8 OFFLINE=0     # 联系不上，或者出了故障
uint8 IDLE=1
uint8 WORKING=2
uint8 GOING_CHARGE=3
uint8 CHARGING=4

string name
uint8 status
string floor        # 在哪一层；正在干活的话，是做完以后在哪一层
float32 battery     # 剩多少电，0 到 1
int32 task          # 在做的任务，没有是 -1
string stage        # 正在做什么：乘电梯的阶段，或者 LOADING、UNLOADING
