cmake_minimum_required(VERSION 3.8)
project(xju_pnc)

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
find_package(map_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_regulated_pure_pursuit_controller REQUIRED)
find_package(nav2_rotation_shim_controller REQUIRED)
find_package(nav2_smac_planner REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(xju_interfaces REQUIRED)

include_directories(include)

# 半结构化道路规划、路径文件读写
add_library(xju_pnc_core SHARED
  src/half_struct_planner.cpp
  src/route_file.cpp)
ament_target_dependencies(
  xju_pnc_core
  "geometry_msgs"
  "map_msgs"
  "nav_msgs"
  "tf2"
  "tf2_geometry_msgs"
  "visualization_msgs"
)

# 状态格子规划器和配套控制器的插件
add_library(lattice_plugins SHARED
  src/lattice_planner.cpp
  src/lattice_controller.cpp)
ament_target_dependencies(
  lattice_plugins
  "geometry_msgs"
  "nav2_core"
  "nav2_regulated_pure_pursuit_controller"
  "nav2_smac_planner"
  "nav_msgs"
  "pluginlib"
  "tf2"
  "tf2_geometry_msgs"
)

# 车头、车尾都能走的控制器插件
add_library(either_end_plugins SHARED src/either_end_controller.cpp)
ament_target_dependencies(
  either_end_plugins
  "geometry_msgs"
  "nav2_core"
  "nav2_costmap_2d"
  "nav2_rotation_shim_controller"
  "pluginlib"
  "tf2"
  "tf2_geometry_msgs"
)

# TEB 局部规划器的插件
add_library(teb_plugins SHARED src/teb_controller.cpp)
ament_target_dependencies(
  teb_plugins
  "geometry_msgs"
  "nav2_core"
  "nav2_costmap_2d"
  "nav_msgs"
  "pluginlib"
)

# 任务状态机
add_executable(state_machine_node src/state_machine_node.cpp)
ament_target_dependencies(
  state_machine_node
  "rclcpp"
  "ament_index_cpp"
  "geometry_msgs"
  "map_msgs"
  "nav2_msgs"
  "nav_msgs"
  "rclcpp_action"
  "sensor_msgs"
  "std_msgs"
  "tf2"
  "tf2_geometry_msgs"
  "tf2_ros"
  "visualization_msgs"
  "xju_interfaces"
)
target_link_libraries(state_machine_node xju_pnc_core)

# 禁行区和目标点桥接
add_executable(nav2_bridge_node src/nav2_bridge_node.cpp)
ament_target_dependencies(
  nav2_bridge_node
  "rclcpp"
  "geometry_msgs"
  "nav2_msgs"
  "xju_interfaces"
)

# 沿墙走
add_executable(wall_follow_node src/wall_follow_node.cpp)
ament_target_dependencies(
  wall_follow_node
  "rclcpp"
  "geometry_msgs"
  "sensor_msgs"
  "tf2"
  "tf2_geometry_msgs"
  "tf2_ros"
  "visualization_msgs"
)

# 动态障碍物
add_executable(dynamic_objects_control_node src/dynamic_objects_control_node.cpp)
ament_target_dependencies(
  dynamic_objects_control_node
  "rclcpp"
  "ros_gz_interfaces"
)

install(TARGETS
  xju_pnc_core
  either_end_plugins
  lattice_plugins
  teb_plugins
  DESTINATION lib)

pluginlib_export_plugin_description_file(nav2_core lattice_plugins.xml)
pluginlib_export_plugin_description_file(nav2_core either_end_plugins.xml)
pluginlib_export_plugin_description_file(nav2_core teb_plugins.xml)

install(DIRECTORY
  include/
  DESTINATION include/${PROJECT_NAME})

install(TARGETS
  state_machine_node
  nav2_bridge_node
  wall_follow_node
  dynamic_objects_control_node
  DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS
  scripts/mprim_to_lattice.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  config
  behavior_trees
  rviz
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_densify_path test/test_densify_path.cpp)
  ament_target_dependencies(test_densify_path "geometry_msgs" "nav_msgs" "tf2" "tf2_geometry_msgs")

  ament_add_gtest(test_either_end test/test_either_end.cpp)

  ament_add_gtest(test_goal_tracker test/test_goal_tracker.cpp)
  ament_target_dependencies(test_goal_tracker "rclcpp" "nav2_msgs" "rclcpp_action")

  ament_add_gtest(test_half_struct_planner test/test_half_struct_planner.cpp)
  ament_target_dependencies(test_half_struct_planner "geometry_msgs" "visualization_msgs")
  target_link_libraries(test_half_struct_planner xju_pnc_core)
  target_compile_definitions(test_half_struct_planner PRIVATE
    MAP_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../xju_slam/map")

  ament_add_gtest(test_path_segment test/test_path_segment.cpp)
  ament_target_dependencies(test_path_segment "geometry_msgs" "nav_msgs" "tf2" "tf2_geometry_msgs")
  target_link_libraries(test_path_segment xju_pnc_core)
  target_compile_definitions(test_path_segment PRIVATE
    PATH_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../xju_slam/path")

  # config 里的每种局部、全局规划，都真的装上用一次
  find_package(rclcpp_lifecycle REQUIRED)
  ament_add_gtest(test_planner_plugins test/test_planner_plugins.cpp TIMEOUT 300)
  ament_target_dependencies(test_planner_plugins
    "geometry_msgs" "nav2_core" "nav2_costmap_2d" "nav_msgs" "pluginlib" "rclcpp_lifecycle")
  target_compile_definitions(test_planner_plugins PRIVATE CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")

  ament_add_gtest(test_route_file test/test_route_file.cpp)
  ament_target_dependencies(test_route_file "geometry_msgs" "map_msgs" "nav_msgs" "tf2" "tf2_geometry_msgs")
  target_link_libraries(test_route_file xju_pnc_core)
  target_compile_definitions(test_route_file PRIVATE
    PATH_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../xju_slam/path")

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

# xju_explore 也用 goal_tracker.hpp
ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_dependencies(rclcpp rclcpp_action)
ament_package()
