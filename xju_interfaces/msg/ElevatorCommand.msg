# 机器人要电梯做什么，xju_elevator 的 elevator_coordinator_node 发布，elevator_link_node 转给电梯
# 电梯一直按最新的一条执行。active 为 false 就是不用电梯了，让它去服务别人

std_msgs/Header header
bool active
string floor          # 要电梯去哪一层。机器人在厅外时是现在这一层，在轿厢里时是目标楼层
bool hold_door        # 到了以后按住门，不让它关
