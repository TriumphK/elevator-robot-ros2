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
    perception_dir = get_package_share_directory("xju_perception")

    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    points_topic = DeclareLaunchArgument(name="points_topic", default_value="vlp_points", description="三维激光点云话题")
    params_file = DeclareLaunchArgument(name="params_file", default_value=os.path.join(perception_dir, "config", "perception.yaml"))
    rviz = DeclareLaunchArgument(name="rviz", default_value="true")

    perception = Node(
        package="xju_perception",
        executable="perception_node",
        name="perception_node",
        parameters=[LaunchConfiguration("params_file"), {"use_sim_time": LaunchConfiguration("use_sim_time")}],
        remappings=[("vlp_points", LaunchConfiguration("points_topic"))],
        output="screen"
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(perception_dir, "rviz", "perception.rviz")],
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        condition=IfCondition(LaunchConfiguration("rviz"))
    )

    ld = LaunchDescription([use_sim_time, points_topic, params_file, rviz, perception, rviz_node])

    return ld
