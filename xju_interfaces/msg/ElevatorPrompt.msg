# 机器人说的话。text 给语音播报或者屏幕，type 给程序用（比如仿真里的调度员）

# 礼让和告知
uint8 GO_FIRST=5        # 您先请
uint8 MAKE_WAY=6        # 我要出去，请让一下
uint8 HELP=8            # 我走不了了，需要工作人员
uint8 THANKS=9          # 谢谢
uint8 PASSING=11        # 我要进出电梯了
uint8 WAIT_NEXT=12      # 您先走，我等下一趟

# 请人代按电梯时才有
uint8 CALL=1            # 请帮我叫电梯
uint8 SELECT_FLOOR=2    # 请帮我按楼层，floor 是要去的楼层
uint8 OPEN_DOOR=3       # 请帮我按开门键
uint8 HOLD_DOOR=4       # 我要进出电梯了，请帮我挡一下门
uint8 TELL_FLOOR=7      # 请告诉我现在是几楼，再帮我按住开门键
uint8 CABIN_FULL=10     # 轿厢里位置不够

std_msgs/Header header
uint8 type
string floor
string text
