# 楼层和电梯区域，xju_elevator 的 floor_manager_node 发布

# status 的取值
uint8 OK=0            # 楼层确定，地图已经换好
uint8 SWITCHING=1     # 正在换地图
uint8 UNCERTAIN=2     # 不确定在哪一层，正在用标签和激光判断
uint8 UNKNOWN=3       # 门开着看了一会儿，还是判断不出来
uint8 ERROR=4         # 换地图失败

std_msgs/Header header
int32 index           # 楼层序号，0 是配置里的第一层
string name
uint8 status
string source         # 楼层是怎么判断出来的：start / height / tag / laser / elevator / person
float32 confidence    # 这个楼层的概率
bool in_cabin         # 机器人在不在轿厢里
float32 match_score   # 激光和当前地图的吻合程度，0 到 1，没有激光时是 nan
string detail
