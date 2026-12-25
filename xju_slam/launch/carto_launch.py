import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    slam_dir = get_package_share_directory("xju_slam")

    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    rviz = DeclareLaunchArgument(name="rviz", default_value="true")

    # cartographer
    cartographer = Node(
        package="cartographer_ros",
        executable="cartographer_node",
        name="cartographer_node",
        arguments=["-configuration_directory", os.path.join(slam_dir, "config"), "-configuration_basename", "xju_carto_2d.lua"],
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        output="screen"
    )
    occupancy_grid = Node(
        package="cartographer_ros",
        executable="cartographer_occupancy_grid_node",
        name="cartographer_occupancy_grid_node",
        arguments=["-resolution", "0.1"],
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        remappings=[("map", "carto_map")],
        output="screen"
    )

    # 把地图转到最长的墙是水平的, carto_map -> map
    rotate_map = Node(
        package="xju_slam",
        executable="rotate_map",
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        respawn=True,
        output="screen"
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(slam_dir, "rviz", "carto.rviz")],
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        condition=IfCondition(LaunchConfiguration("rviz"))
    )

    ld = LaunchDescription([use_sim_time, rviz, cartographer, occupancy_grid, rotate_map, rviz_node])

    return ld
