cmake_minimum_required(VERSION 3.8)
project(xju_rl_scheduler)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# 训练和比较要跑很多天，没有指定编译类型时也打开优化
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Threads REQUIRED)
find_package(xju_scheduler REQUIRED)

include_directories(include)

# 调度：派活、安排充电，由训练好的网络选
add_executable(rl_scheduler_node src/rl_scheduler_node.cpp)
ament_target_dependencies(
  rl_scheduler_node
  "rclcpp"
  "ament_index_cpp"
  "xju_scheduler"
)

# 训练，和别的派法比较，都不用 ROS，只用 xju_scheduler 里的快速仿真
foreach(tool train_rl compare_policies)
  add_executable(${tool} tools/${tool}.cpp)
  ament_target_dependencies(${tool} "xju_scheduler")
  target_link_libraries(${tool} Threads::Threads)
endforeach()
# 训练大部分时间在算 tanh，打开以后成批地算，快两倍多
target_compile_options(train_rl PRIVATE -ffast-math)

install(TARGETS
  rl_scheduler_node
  train_rl
  compare_policies
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rl_policy test/test_rl_policy.cpp)
  ament_target_dependencies(test_rl_policy "xju_scheduler")
  target_link_libraries(test_rl_policy Threads::Threads)
  target_compile_definitions(test_rl_policy PRIVATE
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
