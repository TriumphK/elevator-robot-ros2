# 电梯升降检测的结果，xju_elevator 的 ride_detector_node 发布

# state 的取值
uint8 UNKNOWN=0       # 判断不了：正在标定，或者 IMU 和气压计都坏了
uint8 STILL=1         # 没有升降
uint8 RIDING=2        # 正在升降

std_msgs/Header header
uint8 state
string source         # 用的是哪些传感器：imu+barometer / imu / barometer / none
int8 direction        # 1 上行，-1 下行
float32 velocity      # 升降速度 m/s

# 最近一趟的结果，每停稳一次 ride_count 加 1
uint32 ride_count
float32 height        # 高度变化 m
float32 height_std    # 高度变化的标准差 m
float32 height_imu    # 只用 IMU 算的，没有时是 nan
float32 height_baro   # 只用气压计算的，没有时是 nan
bool reliable         # false 表示 IMU 和气压计对不上，或者中途丢了数据，高度只能参考
string note           # reliable 为 false 时的原因，见 xju_elevator/doc/ride_detector_node.md
