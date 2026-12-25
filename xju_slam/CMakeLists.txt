cmake_minimum_required(VERSION 3.8)
project(xju_slam)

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
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

include_directories(include)

# 重定位
add_executable(xju_relocation src/xju_relocation.cpp)
ament_target_dependencies(
  xju_relocation
  "rclcpp"
  "geometry_msgs"
  "nav_msgs"
  "sensor_msgs"
  "tf2"
  "tf2_geometry_msgs"
  "tf2_ros"
)

# 地图摆正
add_executable(rotate_map src/rotate_map.cpp)
ament_target_dependencies(
  rotate_map
  "rclcpp"
  "geometry_msgs"
  "nav_msgs"
  "OpenCV"
  "tf2"
  "tf2_ros"
  "visualization_msgs"
)

install(TARGETS
  xju_relocation
  rotate_map
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  config
  map
  path
  rviz
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_range_relocate test/test_range_relocate.cpp)
  ament_target_dependencies(test_range_relocate "nav_msgs" "sensor_msgs")
  target_compile_definitions(test_range_relocate PRIVATE
    MAP_DIR="${CMAKE_CURRENT_SOURCE_DIR}/map")

  ament_add_gtest(test_map_rotation test/test_map_rotation.cpp)
  ament_target_dependencies(test_map_rotation "nav_msgs" "OpenCV")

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
