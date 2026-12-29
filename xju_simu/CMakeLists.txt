cmake_minimum_required(VERSION 3.8)
project(xju_simu)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rmf_lift_msgs REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(xju_interfaces REQUIRED)
find_package(yaml-cpp REQUIRED)

# 里程计转发
add_executable(xju_bridge_node src/xju_bridge_node.cpp)
ament_target_dependencies(
  xju_bridge_node
  "rclcpp"
  "geometry_msgs"
  "nav_msgs"
  "sensor_msgs"
  "tf2"
  "tf2_geometry_msgs"
  "xju_interfaces"
)

# 速度指令转阿克曼指令
add_executable(twist_to_ackermann src/twist_to_ackermann.cpp)
ament_target_dependencies(
  twist_to_ackermann
  "rclcpp"
  "ackermann_msgs"
  "geometry_msgs"
)

# 阿克曼指令转各轮转速和转向角
add_executable(servo_commands src/servo_commands.cpp)
ament_target_dependencies(
  servo_commands
  "rclcpp"
  "ackermann_msgs"
  "std_msgs"
)

# 键盘遥控
add_executable(teleop_key src/teleop_key.cpp)
ament_target_dependencies(
  teleop_key
  "rclcpp"
  "geometry_msgs"
)

# 传感器故障注入
add_executable(sensor_fault_node src/sensor_fault_node.cpp)
ament_target_dependencies(
  sensor_fault_node
  "rclcpp"
  "geometry_msgs"
  "nav_msgs"
  "rmf_lift_msgs"
  "sensor_msgs"
  "tf2_ros"
  "xju_interfaces"
)

# 仿真里的电池
add_executable(battery_sim_node src/battery_sim_node.cpp)
ament_target_dependencies(
  battery_sim_node
  "rclcpp"
  "nav_msgs"
  "sensor_msgs"
  "tf2"
  "tf2_ros"
  "xju_interfaces"
)

# 仿真里电梯的通信接口
add_executable(elevator_server_node src/elevator_server_node.cpp)
ament_target_dependencies(
  elevator_server_node
  "rclcpp"
  "rmf_lift_msgs"
  "ros_gz_interfaces"
  "std_msgs"
)

# 仿真里代替机械臂按电梯按钮
add_executable(button_arm_node src/button_arm_node.cpp)
ament_target_dependencies(
  button_arm_node
  "rclcpp"
  "geometry_msgs"
  "nav_msgs"
  "rclcpp_action"
  "ros_gz_interfaces"
  "std_msgs"
  "tf2"
  "tf2_geometry_msgs"
  "xju_interfaces"
)

# 仿真里的电梯调度员
add_executable(elevator_attendant_node src/elevator_attendant_node.cpp)
ament_target_dependencies(
  elevator_attendant_node
  "rclcpp"
  "nav_msgs"
  "ros_gz_interfaces"
  "std_msgs"
  "xju_interfaces"
)

# 仿真里的乘客
add_executable(elevator_passenger_node src/elevator_passenger_node.cpp)
ament_target_dependencies(
  elevator_passenger_node
  "rclcpp"
  "geometry_msgs"
  "nav_msgs"
  "ros_gz_interfaces"
  "std_msgs"
)
target_link_libraries(elevator_passenger_node yaml-cpp::yaml-cpp)

install(TARGETS
  xju_bridge_node
  twist_to_ackermann
  servo_commands
  teleop_key
  sensor_fault_node
  battery_sim_node
  elevator_server_node
  button_arm_node
  elevator_attendant_node
  elevator_passenger_node
  DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS
  scripts/ackermann_teleop.py
  scripts/classic_world_to_gz.py
  scripts/make_elevator_world.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  config
  urdf
  worlds
  models
  media
  rviz
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # 大括号和缩进沿用 Learning_ROS2_Foxy_FromZXZ 的写法（见仓库根目录 .clang-format），
  # 与 ament 默认的格式检查规则不同，所以关掉格式类检查
  set(AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_uncrustify
    ament_cmake_cpplint
    ament_cmake_copyright
    ament_cmake_flake8
    ament_cmake_pep257)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
