# 电梯自己报告的状态，xju_elevator 的 elevator_link_node 整理以后发布，和机器人自己的传感器互相核对

# door 的取值
uint8 DOOR_UNKNOWN=0
uint8 DOOR_CLOSED=1
uint8 DOOR_MOVING=2
uint8 DOOR_OPEN=3

std_msgs/Header header
bool connected        # 通信正常，而且电梯没有在检修、消防模式
int32 floor           # 在哪一层，配置里的楼层序号，-1 是不知道
string name
uint8 door
bool moving
string destination    # 机器人要去的楼层里，电梯已经接受的那个，没有就是空的
string detail         # connected 为 false 时的原因
