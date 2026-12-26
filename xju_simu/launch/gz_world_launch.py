import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
# 文件包含相关
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

"""
    所有仿真场景共用的启动文件: 启动 Gazebo, 生成小车, 桥接话题
    ---其他 launch 文件用不同的 world 和 model 包含它
"""

def generate_launch_description():
    simu_dir = get_package_share_directory("xju_simu")
    gz_dir = get_package_share_directory("ros_gz_sim")

    # param
    world = DeclareLaunchArgument(name="world", default_value="simple.sdf", description="worlds 目录下的场景文件")
    model = DeclareLaunchArgument(name="model", default_value="xju_model.urdf.xacro", description="urdf 目录下的车型文件")
    model_args = DeclareLaunchArgument(name="model_args", default_value="", description="传给车型文件的 xacro 参数, 比如 camera_rate:=5")
    bridge_config = DeclareLaunchArgument(name="bridge_config", default_value="bridge_diff.yaml", description="config 目录下的桥接配置")
    x_pos = DeclareLaunchArgument(name="x_pos", default_value="0.0")
    y_pos = DeclareLaunchArgument(name="y_pos", default_value="0.0")
    z_pos = DeclareLaunchArgument(name="z_pos", default_value="0.07")
    gui = DeclareLaunchArgument(name="gui", default_value="true", description="false 时只开服务端, 不显示界面")
    gui_config = DeclareLaunchArgument(name="gui_config", default_value="", description="Gazebo 界面配置, 主要是视角, 空的用默认的")
    bridge_node = DeclareLaunchArgument(name="bridge_node", default_value="true", description="是否启动 xju_bridge_node")

    # gazebo
    gazebo = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(gz_dir, "launch", "gz_sim.launch.py")
        ),
        launch_arguments=[
            ("gz_args", [
                PathJoinSubstitution([simu_dir, "worlds", LaunchConfiguration("world")]),
                " -r -v 2",
                PythonExpression(["'' if '", LaunchConfiguration("gui"), "'.lower() == 'true' else ' -s --headless-rendering'"]),
                PythonExpression(["' --gui-config ", LaunchConfiguration("gui_config"), "' if '", LaunchConfiguration("gui_config"), "' else ''"])
            ]),
            ("on_exit_shutdown", "true")
        ]
    )

    # urdf
    robot_description = ParameterValue(
        Command(["xacro ", PathJoinSubstitution([simu_dir, "urdf", LaunchConfiguration("model")]), " ", LaunchConfiguration("model_args")]),
        value_type=str
    )
    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "publish_frequency": 50.0, "use_sim_time": True}]
    )

    # spawn
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-world", "default", "-topic", "robot_description", "-name", "xju",
                   "-x", LaunchConfiguration("x_pos"),
                   "-y", LaunchConfiguration("y_pos"),
                   "-z", LaunchConfiguration("z_pos")],
        output="screen"
    )

    # gazebo <-> ros2
    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gz_bridge",
        parameters=[{"config_file": PathJoinSubstitution([simu_dir, "config", LaunchConfiguration("bridge_config")]),
                     "use_sim_time": True}],
        output="screen"
    )

    # 指令与反馈对比
    xju_bridge = Node(
        package="xju_simu",
        executable="xju_bridge_node",
        name="xju_bridge",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("bridge_node"))
    )

    ld = LaunchDescription([world, model, model_args, bridge_config, x_pos, y_pos, z_pos, gui, gui_config, bridge_node,
                            gazebo, state_publisher, spawn, gz_bridge, xju_bridge])

    return ld
