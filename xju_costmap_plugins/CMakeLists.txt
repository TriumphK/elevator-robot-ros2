cmake_minimum_required(VERSION 3.8)
project(xju_costmap_plugins)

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
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(xju_interfaces REQUIRED)

include_directories(include)

# 禁行区图层
add_library(keep_out_layer SHARED
  src/keep_out_layer.cpp)
ament_target_dependencies(
  keep_out_layer
  "rclcpp"
  "geometry_msgs"
  "nav2_costmap_2d"
  "pluginlib"
  "rclcpp_lifecycle"
  "tf2"
  "tf2_geometry_msgs"
  "tf2_ros"
  "xju_interfaces"
)

install(TARGETS
  keep_out_layer
  DESTINATION lib)

pluginlib_export_plugin_description_file(nav2_costmap_2d keep_out_layer_plugin.xml)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_keep_out_layer test/test_keep_out_layer.cpp)
  ament_target_dependencies(test_keep_out_layer "rclcpp" "geometry_msgs" "nav2_costmap_2d" "rclcpp_lifecycle" "tf2_ros" "xju_interfaces")
  target_link_libraries(test_keep_out_layer keep_out_layer)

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
