from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    size_of_cell = DeclareLaunchArgument(name="size_of_cell", default_value="7", description="行距, 单位是栅格数")
    free_threshold = DeclareLaunchArgument(name="free_threshold", default_value="75", description="代价不超过它的栅格才能走, 0-254")
    debug_path = DeclareLaunchArgument(name="debug_path", default_value="", description="中间结果的保存前缀, 如 /tmp/clean_path_")

    path_planning = Node(
        package="coverage_path_planner",
        executable="path_planning_node",
        parameters=[{
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "size_of_cell": LaunchConfiguration("size_of_cell"),
            "free_threshold": LaunchConfiguration("free_threshold"),
            "debug_path": ParameterValue(LaunchConfiguration("debug_path"), value_type=str)
        }],
        output="screen"
    )

    ld = LaunchDescription([use_sim_time, size_of_cell, free_threshold, debug_path, path_planning])

    return ld
