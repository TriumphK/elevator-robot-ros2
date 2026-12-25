import os
from launch import LaunchDescription
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
# 文件包含相关
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # param
    x_pos = DeclareLaunchArgument(name="x_pos", default_value="0.0")
    y_pos = DeclareLaunchArgument(name="y_pos", default_value="0.0")
    z_pos = DeclareLaunchArgument(name="z_pos", default_value="0.07")
    gui = DeclareLaunchArgument(name="gui", default_value="true")

    # 墙上贴满画的房间, 给视觉 SLAM 用
    gz_world = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(get_package_share_directory("xju_simu"), "launch", "gz_world_launch.py")
        ),
        launch_arguments=[
            ("world", "indoor20x20.sdf"),
            ("x_pos", LaunchConfiguration("x_pos")),
            ("y_pos", LaunchConfiguration("y_pos")),
            ("z_pos", LaunchConfiguration("z_pos")),
            ("gui", LaunchConfiguration("gui"))
        ]
    )

    ld = LaunchDescription([x_pos, y_pos, z_pos, gui, gz_world])

    return ld
