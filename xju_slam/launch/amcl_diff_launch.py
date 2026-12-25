import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    params_file = DeclareLaunchArgument(name="amcl_params_file",
                                        default_value=os.path.join(get_package_share_directory("xju_slam"), "config", "amcl.yaml"))

    # amcl 是生命周期节点, 由 lifecycle_manager 依次配置、激活
    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        parameters=[LaunchConfiguration("amcl_params_file"), {"use_sim_time": LaunchConfiguration("use_sim_time")}],
        output="screen"
    )
    manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_amcl",
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time"), "autostart": True, "node_names": ["amcl"]}],
        output="screen"
    )

    ld = LaunchDescription([use_sim_time, params_file, amcl, manager])

    return ld
