import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

"""
    乘电梯的六个节点: 传感器监视、升降检测、楼层管理、和电梯通信、流程、语音播报
    ---不包括定位和导航, 那些已经在运行时用这个文件
"""

def generate_launch_description():
    elevator_dir = get_package_share_directory("xju_elevator")
    config_dir = os.path.join(elevator_dir, "config")

    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    params_file = DeclareLaunchArgument(name="params_file", default_value=os.path.join(config_dir, "elevator.yaml"), description="楼层和电梯的配置")
    voice_file = DeclareLaunchArgument(name="voice_file", default_value=os.path.join(config_dir, "elevator_voice.yaml"), description="机器人说的话")
    voice = DeclareLaunchArgument(name="voice", default_value="true", description="是否出声, false 就只发文字")
    voice_dir = DeclareLaunchArgument(name="voice_dir", default_value=os.path.join(elevator_dir, "voice"), description="录音的目录")
    initial_floor = DeclareLaunchArgument(name="initial_floor", default_value="F1", description="启动时在哪一层")

    params = [LaunchConfiguration("params_file"), {"use_sim_time": LaunchConfiguration("use_sim_time")}]

    # 传感器监视和切换, scan 和 cmd_vel 都由它发布
    sensor_guard = Node(
        package="xju_elevator",
        executable="sensor_guard_node",
        parameters=params,
        output="screen"
    )
    # 升降检测
    ride_detector = Node(
        package="xju_elevator",
        executable="ride_detector_node",
        parameters=params,
        output="screen"
    )
    # 楼层判断和换地图
    floor_manager = Node(
        package="xju_elevator",
        executable="floor_manager_node",
        parameters=params + [{"initial_floor": LaunchConfiguration("initial_floor")}],
        output="screen"
    )
    # 和电梯通信: 呼梯、选层、按住门, 读取电梯的状态
    elevator_link = Node(
        package="xju_elevator",
        executable="elevator_link_node",
        parameters=params,
        output="screen"
    )
    # 乘梯流程, 提供动作 go_to_floor
    coordinator = Node(
        package="xju_elevator",
        executable="elevator_coordinator_node",
        parameters=params + [LaunchConfiguration("voice_file")],
        output="screen"
    )
    # 把机器人说的话念出来
    voice_player = Node(
        package="xju_elevator",
        executable="voice_node",
        parameters=params + [LaunchConfiguration("voice_file"), {"voice_dir": LaunchConfiguration("voice_dir")}],
        condition=IfCondition(LaunchConfiguration("voice")),
        output="screen"
    )

    ld = LaunchDescription([use_sim_time, params_file, voice_file, voice, voice_dir, initial_floor,
                            sensor_guard, ride_detector, floor_manager, elevator_link, coordinator, voice_player])

    return ld
