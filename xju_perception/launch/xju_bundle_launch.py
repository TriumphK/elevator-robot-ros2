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
    image_topic = DeclareLaunchArgument(name="image_topic", default_value="/camera_front/image")
    info_topic = DeclareLaunchArgument(name="info_topic", default_value="/camera_front/camera_info")

    # 识别码板, 发布 相机 -> ar_marker_8 的 TF
    apriltag = Node(
        package="apriltag_ros",
        executable="apriltag_node",
        name="apriltag",
        parameters=[os.path.join(get_package_share_directory("xju_perception"), "config", "apriltag.yaml"),
                    {"use_sim_time": LaunchConfiguration("use_sim_time")}],
        remappings=[("image_rect", LaunchConfiguration("image_topic")), ("camera_info", LaunchConfiguration("info_topic"))],
        output="screen"
    )

    ld = LaunchDescription([use_sim_time, image_topic, info_topic, apriltag])

    return ld
