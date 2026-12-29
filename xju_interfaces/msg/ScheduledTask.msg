# 调度里的一件任务，task_scheduler_node 发布

# urgency 的取值
uint8 URGENT=0      # 急件
uint8 NORMAL=1      # 普通配送
uint8 FLEXIBLE=2    # 不急的，例如巡检

# status 的取值
uint8 WAITING=0     # 等着派
uint8 DOING=1       # 在做
uint8 DONE=2        # 做完了
uint8 FAILED=3      # 取到东西以后出了问题，要人来处理

int32 id
string name
uint8 urgency
uint8 status
string from_floor
string to_floor
string robot                          # 哪台机器人在做，还没派就是空的
builtin_interfaces/Time created       # 什么时候提出来的
builtin_interfaces/Time due           # 最晚什么时候做完
builtin_interfaces/Time finished      # 什么时候做完的
