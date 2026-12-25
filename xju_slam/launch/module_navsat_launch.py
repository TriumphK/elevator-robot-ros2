import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    config = os.path.join(get_package_share_directory("xju_slam"), "config", "navsat.yaml")

    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")

    # GPS 融合, 给 LIO-SAM 用
    ekf_gps = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_gps",
        parameters=[config, {"use_sim_time": LaunchConfiguration("use_sim_time")}],
        remappings=[("odometry/filtered", "odometry/navsat")],
        respawn=True
    )
    navsat = Node(
        package="robot_localization",
        executable="navsat_transform_node",
        name="navsat",
        parameters=[config, {"use_sim_time": LaunchConfiguration("use_sim_time")}],
        remappings=[("imu", "imu"), ("gps/fix", "gps/fix"), ("odometry/filtered", "odometry/navsat")],
        respawn=True
    )

    ld = LaunchDescription([use_sim_time, ekf_gps, navsat])

    return ld
