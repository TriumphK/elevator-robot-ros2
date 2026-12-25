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

def generate_launch_description():
    slam_dir = get_package_share_directory("xju_slam")

    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    map_yaml = DeclareLaunchArgument(name="map", default_value="simple.yaml", description="xju_slam/map 目录下的文件名, 或者完整路径")
    rviz = DeclareLaunchArgument(name="rviz", default_value="true")

    # 地图 + 重定位 + AMCL
    map_server = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(slam_dir, "launch", "map_server_launch.py")
        ),
        launch_arguments=[("map", LaunchConfiguration("map")), ("use_sim_time", LaunchConfiguration("use_sim_time"))]
    )
    relocation = Node(
        package="xju_slam",
        executable="xju_relocation",
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        output="screen"
    )
    amcl = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(slam_dir, "launch", "amcl_diff_launch.py")
        ),
        launch_arguments=[("use_sim_time", LaunchConfiguration("use_sim_time"))]
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(slam_dir, "rviz", "slam.rviz")],
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        condition=IfCondition(LaunchConfiguration("rviz"))
    )

    ld = LaunchDescription([use_sim_time, map_yaml, rviz, map_server, relocation, amcl, rviz_node])

    return ld
