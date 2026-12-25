import os
from launch import LaunchDescription
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
# 文件包含相关
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory("xju_simu"), "launch")

    # param
    x_pos = DeclareLaunchArgument(name="x_pos", default_value="0.0")
    y_pos = DeclareLaunchArgument(name="y_pos", default_value="0.0")
    z_pos = DeclareLaunchArgument(name="z_pos", default_value="0.07")
    gui = DeclareLaunchArgument(name="gui", default_value="true")
    teleop = DeclareLaunchArgument(name="teleop", default_value="true", description="是否打开键盘遥控窗口")

    # 阿克曼小车
    gz_world = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(launch_dir, "gz_world_launch.py")
        ),
        launch_arguments=[
            ("world", "simple.sdf"),
            ("model", "xju_ackermann_model.urdf.xacro"),
            ("bridge_config", "bridge_ackermann.yaml"),
            ("bridge_node", "false"),
            ("x_pos", LaunchConfiguration("x_pos")),
            ("y_pos", LaunchConfiguration("y_pos")),
            ("z_pos", LaunchConfiguration("z_pos")),
            ("gui", LaunchConfiguration("gui"))
        ]
    )

    # 控制器
    control = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(launch_dir, "ackermann_control_launch.py")
        )
    )

    # 键盘遥控
    ackermann_teleop = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(launch_dir, "ackermann_teleop_launch.py")
        ),
        condition=IfCondition(LaunchConfiguration("teleop"))
    )

    ld = LaunchDescription([x_pos, y_pos, z_pos, gui, teleop, gz_world, control, ackermann_teleop])

    return ld
