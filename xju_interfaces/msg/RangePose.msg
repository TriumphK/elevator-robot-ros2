# 测距锚点的一次测量，来自原 rosinrange_msg/RangePose，供 amcl3d 使用
std_msgs/Header header
uint64 source_id                # 锚点编号
uint64 destination_id           # 标签编号
float64 range                   # 距离 m
geometry_msgs/Point position    # 锚点在 map 坐标系下的位置
