import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    slam_dir = get_package_share_directory("xju_slam")

    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    map3d = DeclareLaunchArgument(name="map3d", default_value="simple.bt", description="xju_slam/map 目录下的文件名, 或者完整路径")
    params_file = DeclareLaunchArgument(name="amcl3d_params_file", default_value=os.path.join(slam_dir, "config", "amcl3d.yaml"))

    amcl3d = Node(
        package="amcl3d",
        executable="amcl3d_node",
        name="amcl3d_node",
        parameters=[LaunchConfiguration("amcl3d_params_file"),
                    {"use_sim_time": LaunchConfiguration("use_sim_time"), "map_path": PathJoinSubstitution([slam_dir, "map", LaunchConfiguration("map3d")])}],
        remappings=[("laser_sensor", "vlp_points"), ("odometry", "odom_transform"), ("radiorange_sensor", "nanotron_node/range")],
        output="screen"
    )

    ld = LaunchDescription([use_sim_time, map3d, params_file, amcl3d])

    return ld
