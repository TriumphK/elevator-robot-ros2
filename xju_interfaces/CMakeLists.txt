cmake_minimum_required(VERSION 3.8)
project(xju_interfaces)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/XjuPose.msg"
  "msg/FusionAnalysis.msg"
  "msg/RangePose.msg"
  "msg/SensorHealth.msg"
  "msg/RideState.msg"
  "msg/FloorState.msg"
  "msg/ElevatorPrompt.msg"
  "msg/ElevatorCar.msg"
  "msg/ElevatorCommand.msg"
  "msg/ScheduledTask.msg"
  "msg/ScheduledRobot.msg"
  "msg/SchedulerState.msg"
  "srv/XjuTask.srv"
  "srv/KeepOutZone.srv"
  "srv/GetPathInZone.srv"
  "srv/SetFloor.srv"
  "srv/SetFault.srv"
  "srv/AddTask.srv"
  "srv/CancelTask.srv"
  "action/GoToFloor.action"
  "action/PressButton.action"
  DEPENDENCIES builtin_interfaces geometry_msgs nav_msgs std_msgs
)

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

ament_export_dependencies(rosidl_default_runtime)
ament_package()
