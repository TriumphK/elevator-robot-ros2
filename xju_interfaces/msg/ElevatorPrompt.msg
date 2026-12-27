# 机器人说的话。text 用语音念出来，也可以显示在屏幕上；detail 是给工作人员看的，不用念
# type 给程序用，比如决定哪一句更要紧，仿真里的调度员也看它

# 告诉别人自己要做什么
uint8 ENTERING=11       # 我要进电梯了，去几楼
uint8 GOING=15          # 我去几楼，还没到。中途停靠时说
uint8 ARRIVING=14       # 快到了，我要出去
uint8 EXITING=13        # 几楼到了，我要出电梯了
uint8 PRESSING=16       # 我要按按钮了。机械臂要伸出来，请人小心

# 礼让
uint8 GO_FIRST=5        # 您先请
uint8 WAIT_NEXT=12      # 您先走，我等下一趟
uint8 STEP_OUT=17       # 我挡住您了，我先出去
uint8 MAKE_WAY=6        # 我要出去，或者要按按钮，请让一下
uint8 THANKS=9          # 谢谢

# 出问题
uint8 HELP=8            # 我遇到问题了，需要工作人员
uint8 RECOVERED=18      # 我恢复了，接着走

# 请人代按电梯时才有
uint8 CALL=1            # 请帮我叫电梯
uint8 SELECT_FLOOR=2    # 请帮我按楼层
uint8 OPEN_DOOR=3       # 请帮我按开门键
uint8 TELL_FLOOR=7      # 请告诉我现在是几楼，再帮我按住开门键

std_msgs/Header header
uint8 type
string floor            # 要去的楼层，配置里的名字，比如 F5
string text
string detail           # 求助时才有：哪些传感器坏了，通信断没断
