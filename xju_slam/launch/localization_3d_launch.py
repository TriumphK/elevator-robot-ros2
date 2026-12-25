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
    map2d = DeclareLaunchArgument(name="map2d", default_value="3dsimple.yaml", description="二维地图, 给导航用, 文件名或者完整路径")
    map3d = DeclareLaunchArgument(name="map3d", default_value="simple.bt", description="八叉树地图, 给定位用, 文件名或者完整路径")
    rviz = DeclareLaunchArgument(name="rviz", default_value="true")

    # 地图 + 重定位 + 三维 AMCL
    map_server = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(slam_dir, "launch", "map_server_launch.py")
        ),
        launch_arguments=[("map", LaunchConfiguration("map2d")), ("use_sim_time", LaunchConfiguration("use_sim_time"))]
    )
    relocation = Node(
        package="xju_slam",
        executable="xju_relocation",
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        output="screen"
    )
    amcl3d = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(slam_dir, "launch", "amcl3d_launch.py")
        ),
        launch_arguments=[("map3d", LaunchConfiguration("map3d")), ("use_sim_time", LaunchConfiguration("use_sim_time"))]
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(slam_dir, "rviz", "amcl3d.rviz")],
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        condition=IfCondition(LaunchConfiguration("rviz"))
    )

    ld = LaunchDescription([use_sim_time, map2d, map3d, rviz, map_server, relocation, amcl3d, rviz_node])

    return ld
