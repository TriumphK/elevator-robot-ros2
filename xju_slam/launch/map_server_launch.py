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
    map_yaml = DeclareLaunchArgument(name="map", default_value="simple.yaml", description="xju_slam/map 目录下的文件名, 或者完整路径")

    # 静态地图, 定位相关的 launch 都包含它
    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        parameters=[{
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "yaml_filename": PathJoinSubstitution([slam_dir, "map", LaunchConfiguration("map")])
        }],
        output="screen"
    )
    manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_map",
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time"), "autostart": True, "node_names": ["map_server"]}],
        output="screen"
    )

    ld = LaunchDescription([use_sim_time, map_yaml, map_server, manager])

    return ld
