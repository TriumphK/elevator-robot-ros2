cmake_minimum_required(VERSION 3.8)
project(amcl3d)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# PCL 查找 FLANN 时会提示 CMP0144，按新策略处理
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(octomap REQUIRED)
find_package(OpenMP REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters kdtree)
find_package(pcl_conversions REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(xju_interfaces REQUIRED)

include_directories(include)

# 栅格地图和粒子滤波算法，来自 catec/amcl3d
add_library(amcl3d_core SHARED
  src/grid3d.cpp
  src/particle_filter.cpp
  src/point_cloud_tools.cpp)
ament_target_dependencies(
  amcl3d_core
  "rclcpp"
  "geometry_msgs"
  "nav_msgs"
  "pcl_conversions"
  "sensor_msgs"
  "octomap"
  "PCL"
)
target_link_libraries(amcl3d_core ${OCTOMAP_LIBRARIES} OpenMP::OpenMP_CXX)

# 定位节点
add_executable(amcl3d_node src/amcl3d_node.cpp)
ament_target_dependencies(
  amcl3d_node
  "rclcpp"
  "geometry_msgs"
  "nav_msgs"
  "pcl_conversions"
  "sensor_msgs"
  "tf2"
  "tf2_eigen"
  "tf2_geometry_msgs"
  "tf2_ros"
  "visualization_msgs"
  "xju_interfaces"
)
target_link_libraries(amcl3d_node amcl3d_core ${PCL_LIBRARIES})

install(TARGETS
  amcl3d_core
  DESTINATION lib)

install(TARGETS
  amcl3d_node
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_amcl3d test/test_amcl3d.cpp)
  ament_target_dependencies(test_amcl3d "rclcpp" "nav_msgs" "sensor_msgs")
  target_link_libraries(test_amcl3d amcl3d_core ${PCL_LIBRARIES})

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
