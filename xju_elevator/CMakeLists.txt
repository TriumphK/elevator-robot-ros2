cmake_minimum_required(VERSION 3.8)
project(xju_elevator)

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
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_map_server REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rmf_lift_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(xju_interfaces REQUIRED)
find_package(xju_pnc REQUIRED)

include_directories(include)

# 传感器监视和切换
add_executable(sensor_guard_node src/sensor_guard_node.cpp)
ament_target_dependencies(
  sensor_guard_node
  "rclcpp"
  "geometry_msgs"
  "nav2_msgs"
  "nav_msgs"
  "sensor_msgs"
  "std_msgs"
  "tf2"
  "tf2_geometry_msgs"
  "tf2_ros"
  "xju_interfaces"
)

# 升降检测
add_executable(ride_detector_node src/ride_detector_node.cpp)
ament_target_dependencies(
  ride_detector_node
  "rclcpp"
  "nav_msgs"
  "sensor_msgs"
  "std_msgs"
  "xju_interfaces"
)

# 楼层判断和换地图
add_executable(floor_manager_node src/floor_manager_node.cpp)
ament_target_dependencies(
  floor_manager_node
  "rclcpp"
  "ament_index_cpp"
  "geometry_msgs"
  "nav2_map_server"
  "nav2_msgs"
  "nav_msgs"
  "sensor_msgs"
  "std_msgs"
  "tf2"
  "tf2_geometry_msgs"
  "tf2_ros"
  "xju_interfaces"
)

# 和电梯通信
add_executable(elevator_link_node src/elevator_link_node.cpp)
ament_target_dependencies(
  elevator_link_node
  "rclcpp"
  "rmf_lift_msgs"
  "xju_interfaces"
)

# 乘梯流程
add_executable(elevator_coordinator_node src/elevator_coordinator_node.cpp)
ament_target_dependencies(
  elevator_coordinator_node
  "rclcpp"
  "geometry_msgs"
  "nav2_msgs"
  "rclcpp_action"
  "sensor_msgs"
  "std_msgs"
  "tf2"
  "tf2_geometry_msgs"
  "tf2_ros"
  "visualization_msgs"
  "xju_interfaces"
  "xju_pnc"
)

# 语音播报
add_executable(voice_node src/voice_node.cpp)
ament_target_dependencies(
  voice_node
  "rclcpp"
  "ament_index_cpp"
  "sensor_msgs"
  "std_msgs"
  "xju_interfaces"
)

install(TARGETS
  sensor_guard_node
  ride_detector_node
  floor_manager_node
  elevator_link_node
  elevator_coordinator_node
  voice_node
  DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS
  scripts/elevator_trial.py
  scripts/make_voice.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  config
  rviz
  voice
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ride_estimator test/test_ride_estimator.cpp)

  ament_add_gtest(test_sensor_input test/test_sensor_input.cpp)

  ament_add_gtest(test_link_monitor test/test_link_monitor.cpp)

  ament_add_gtest(test_sensor_monitor test/test_sensor_monitor.cpp)

  ament_add_gtest(test_floor test/test_floor.cpp)
  ament_target_dependencies(test_floor "nav2_map_server" "nav_msgs")
  target_compile_definitions(test_floor PRIVATE
    MAP_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../xju_slam/map")

  ament_add_gtest(test_people_tracker test/test_people_tracker.cpp)

  ament_add_gtest(test_doorway_monitor test/test_doorway_monitor.cpp)
  ament_target_dependencies(test_doorway_monitor "sensor_msgs")

  ament_add_gtest(test_ride_coordinator test/test_ride_coordinator.cpp)
  ament_target_dependencies(test_ride_coordinator "sensor_msgs")

  ament_add_gtest(test_collision_brake test/test_collision_brake.cpp)
  ament_target_dependencies(test_collision_brake "sensor_msgs")

  ament_add_gtest(test_scan_slice test/test_scan_slice.cpp)
  ament_target_dependencies(test_scan_slice "sensor_msgs" "tf2")

  ament_add_gtest(test_voice test/test_voice.cpp)
  ament_target_dependencies(test_voice "rclcpp" "sensor_msgs" "xju_interfaces")
  target_compile_definitions(test_voice PRIVATE
    CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")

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
