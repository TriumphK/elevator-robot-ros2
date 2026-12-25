cmake_minimum_required(VERSION 3.8)
project(coverage_path_planner)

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
find_package(geometry_msgs REQUIRED)
find_package(map_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(xju_interfaces REQUIRED)

include_directories(include)

# 规划算法
add_library(coverage_path_planner_core SHARED
  src/coverage_path_planner.cpp
  src/free_space_calculator.cpp
  src/bezier_trajectory_generator_waypoint.cpp)
ament_target_dependencies(
  coverage_path_planner_core
  "rclcpp"
  "geometry_msgs"
  "nav2_costmap_2d"
  "nav_msgs"
  "OpenCV"
)

# 规划节点
add_executable(path_planning_node src/path_planning_node.cpp)
ament_target_dependencies(
  path_planning_node
  "rclcpp"
  "map_msgs"
  "nav2_costmap_2d"
  "nav_msgs"
  "xju_interfaces"
)
target_link_libraries(path_planning_node coverage_path_planner_core)

install(TARGETS
  coverage_path_planner_core
  DESTINATION lib)

install(TARGETS
  path_planning_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_coverage_path_planner test/test_coverage_path_planner.cpp)
  ament_target_dependencies(test_coverage_path_planner "nav2_costmap_2d" "nav_msgs")
  target_link_libraries(test_coverage_path_planner coverage_path_planner_core)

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
