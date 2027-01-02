import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
# 文件包含相关
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

"""
    定位 + 导航 + 标签识别 + 乘电梯, 配合 xju_simu 的 elevator_world_launch.py 使用
"""

def generate_launch_description():
    elevator_dir = get_package_share_directory("xju_elevator")

    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    params_file = DeclareLaunchArgument(name="params_file", default_value=os.path.join(elevator_dir, "config", "elevator.yaml"), description="楼层和电梯的配置")
    voice_file = DeclareLaunchArgument(name="voice_file", default_value=os.path.join(elevator_dir, "config", "elevator_voice.yaml"), description="机器人说的话")
    voice = DeclareLaunchArgument(name="voice", default_value="true", description="是否出声, false 就只发文字")
    voice_dir = DeclareLaunchArgument(name="voice_dir", default_value=os.path.join(elevator_dir, "voice"), description="录音的目录")
    initial_floor = DeclareLaunchArgument(name="initial_floor", default_value="F1", description="启动时在哪一层")
    map_yaml = DeclareLaunchArgument(name="map", default_value="elevator_f1.yaml", description="启动时那一层的地图, xju_slam/map 目录下的文件名, 或者完整路径")
    tag = DeclareLaunchArgument(name="tag", default_value="true", description="是否识别楼层标签")
    controller = DeclareLaunchArgument(name="controller", default_value="teb", description="在厅里走用的局部规划, xju_pnc/config/controllers 目录下的文件名")
    planner = DeclareLaunchArgument(name="planner", default_value="navfn", description="全局规划, xju_pnc/config/planners 目录下的文件名")
    rviz = DeclareLaunchArgument(name="rviz", default_value="true")

    # 定位和导航。速度先发到 cmd_vel_smoothed, 由 sensor_guard_node 检查以后再给底盘
    navigation = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(get_package_share_directory("xju_pnc"), "launch", "navigation_launch.py")
        ),
        launch_arguments=[
            ("use_sim_time", LaunchConfiguration("use_sim_time")),
            ("map", LaunchConfiguration("map")),
            ("controller", LaunchConfiguration("controller")),
            ("planner", LaunchConfiguration("planner")),
            ("vehicle_params", os.path.join(elevator_dir, "config", "elevator_nav.yaml")),
            ("cmd_vel_topic", "cmd_vel_smoothed"),
            ("tasks", "false"),
            ("rviz", LaunchConfiguration("rviz")),
            ("rviz_config", os.path.join(elevator_dir, "rviz", "elevator.rviz"))
        ]
    )
    # 乘电梯
    elevator_nodes = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(elevator_dir, "launch", "elevator_nodes_launch.py")
        ),
        launch_arguments=[
            ("use_sim_time", LaunchConfiguration("use_sim_time")),
            ("params_file", LaunchConfiguration("params_file")),
            ("voice_file", LaunchConfiguration("voice_file")),
            ("voice", LaunchConfiguration("voice")),
            ("voice_dir", LaunchConfiguration("voice_dir")),
            ("initial_floor", LaunchConfiguration("initial_floor"))
        ]
    )
    # 识别楼层标签
    apriltag = Node(
        package="apriltag_ros",
        executable="apriltag_node",
        name="apriltag",
        parameters=[os.path.join(elevator_dir, "config", "elevator_tag.yaml"), {"use_sim_time": LaunchConfiguration("use_sim_time")}],
        remappings=[("image_rect", "camera_front/image"), ("camera_info", "camera_front/camera_info")],
        condition=IfCondition(LaunchConfiguration("tag")),
        output="screen"
    )

    ld = LaunchDescription([use_sim_time, params_file, voice_file, voice, voice_dir, initial_floor, map_yaml, tag, controller, planner, rviz,
                            navigation, elevator_nodes, apriltag])

    return ld
