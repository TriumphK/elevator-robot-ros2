cmake_minimum_required(VERSION 3.8)
project(xju_explore)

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
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(xju_pnc REQUIRED)

include_directories(include)

# 边界搜索
add_library(xju_explore_core SHARED
  src/frontier_search.cpp)
ament_target_dependencies(
  xju_explore_core
  "geometry_msgs"
  "nav_msgs"
  "OpenCV"
  "tf2"
  "tf2_geometry_msgs"
)

# 探索节点
add_executable(explore_node src/explore_node.cpp)
ament_target_dependencies(
  explore_node
  "rclcpp"
  "geometry_msgs"
  "nav2_msgs"
  "nav_msgs"
  "std_srvs"
  "tf2"
  "tf2_geometry_msgs"
  "tf2_ros"
  "xju_pnc"
)
target_link_libraries(explore_node xju_explore_core)

install(TARGETS
  xju_explore_core
  DESTINATION lib)

install(TARGETS
  explore_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  config
  rviz
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_frontier_search test/test_frontier_search.cpp)
  ament_target_dependencies(test_frontier_search "geometry_msgs" "nav_msgs" "OpenCV")
  target_link_libraries(test_frontier_search xju_explore_core)
  target_compile_definitions(test_frontier_search PRIVATE
    MAP_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../xju_slam/map")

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
