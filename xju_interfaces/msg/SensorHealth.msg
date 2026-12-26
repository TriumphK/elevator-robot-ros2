# 传感器健康状况，xju_elevator 的 sensor_guard_node 发布

# states 的取值
uint8 OK=0
uint8 LOST=1         # 超时没有数据
uint8 FROZEN=2       # 数据一直不变，多半是驱动卡死了
uint8 INVALID=3      # 有数据，但是数值不合理

std_msgs/Header header
string[] names       # laser lidar3d depth camera imu barometer odom ultrasonic
uint8[] states       # 和 names 一一对应
string[] details     # 不正常时的说明
string scan_source   # 现在的 scan 来自哪个传感器：laser / lidar3d / depth / none
float32 speed_limit  # 现在允许的最高速度 m/s，0 表示不限制
bool can_move        # 能不能走。测距传感器全坏或者里程计坏了就不能走
