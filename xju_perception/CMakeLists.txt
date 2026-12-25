cmake_minimum_required(VERSION 3.8)
project(xju_perception)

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
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
find_package(pcl_conversions REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

include_directories(include)

# 点云处理和跟踪算法
add_library(xju_perception_core SHARED
  src/point_cloud_filter.cpp
  src/segment.cpp
  src/bounding_box.cpp
  src/tracking.cpp
  src/ukf.cpp)
ament_target_dependencies(
  xju_perception_core
  "Eigen3"
  "geometry_msgs"
  "PCL"
  "pcl_conversions"
)

# 感知节点
add_executable(perception_node src/perception_node.cpp)
ament_target_dependencies(
  perception_node
  "rclcpp"
  "geometry_msgs"
  "pcl_conversions"
  "sensor_msgs"
  "tf2"
  "tf2_geometry_msgs"
  "tf2_ros"
  "visualization_msgs"
)
target_link_libraries(perception_node xju_perception_core ${PCL_LIBRARIES})

install(TARGETS
  xju_perception_core
  DESTINATION lib)

install(TARGETS
  perception_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  config
  rviz
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_perception test/test_perception.cpp)
  ament_target_dependencies(test_perception "geometry_msgs" "PCL" "pcl_conversions")
  target_link_libraries(test_perception xju_perception_core)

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
