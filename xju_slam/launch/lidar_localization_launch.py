import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

"""
    在点云地图里做三维定位, 用 lidar_localization_ros2 代替原来的 hdl_localization 和 hdl_global_localization
    ---那两个包只有 ROS 1 版本
"""

def generate_launch_description():
    slam_dir = get_package_share_directory("xju_slam")

    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    map_pcd = DeclareLaunchArgument(name="map_pcd", default_value="3dsimple.pcd", description="xju_slam/map 目录下的文件名, 或者完整路径")
    points_topic = DeclareLaunchArgument(name="points_topic", default_value="/vlp_points")
    rviz = DeclareLaunchArgument(name="rviz", default_value="true")

    localization = Node(
        package="lidar_localization_ros2",
        executable="lidar_localization_node",
        name="lidar_localization",
        parameters=[os.path.join(slam_dir, "config", "lidar_localization.yaml"),
                    {"use_sim_time": LaunchConfiguration("use_sim_time"), "map_path": PathJoinSubstitution([slam_dir, "map", LaunchConfiguration("map_pcd")])}],
        remappings=[("cloud", LaunchConfiguration("points_topic")), ("odom", "/odom"), ("imu", "/imu")],
        output="screen"
    )
    # lidar_localization 是生命周期节点
    manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_lidar_localization",
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time"), "autostart": True,
                     "bond_timeout": 0.0, "node_names": ["lidar_localization"]}],
        output="screen"
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(slam_dir, "rviz", "lidar_localization.rviz")],
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        condition=IfCondition(LaunchConfiguration("rviz"))
    )

    ld = LaunchDescription([use_sim_time, map_pcd, points_topic, rviz, localization, manager, rviz_node])

    return ld
