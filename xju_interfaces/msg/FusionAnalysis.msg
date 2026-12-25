# 指令与反馈对比，配合 PlotJuggler 画曲线看底盘跟随效果
float32 linear_control    # 线速度指令 m/s
float32 linear_feedback   # 线速度反馈 m/s
float32 angular_control   # 角速度指令 rad/s
float32 angular_feedback  # 角速度反馈 rad/s
float32 lwheel_control    # 左轮转速指令 rad/s
float32 lwheel_feedback   # 左轮转速反馈 rad/s
float32 lwheel_acc        # 左轮角加速度 rad/s^2
float32 rwheel_control    # 右轮转速指令 rad/s
float32 rwheel_feedback   # 右轮转速反馈 rad/s
float32 rwheel_acc        # 右轮角加速度 rad/s^2
XjuPose odom_pose         # odom 位置
