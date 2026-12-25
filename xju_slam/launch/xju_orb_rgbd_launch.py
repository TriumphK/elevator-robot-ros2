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
    vocabulary = DeclareLaunchArgument(name="vocabulary", description="ORBvoc.txt 的完整路径, 在 ORB_SLAM3 源码的 Vocabulary 目录下")
    settings = DeclareLaunchArgument(name="settings",
                                     default_value=os.path.join(get_package_share_directory("xju_slam"), "config", "orb_rgbd.yaml"))

    # RGB-D ORB-SLAM3, 用 ORB_SLAM3_ROS2 包
    orb_slam = Node(
        package="orbslam3",
        executable="rgbd",
        arguments=[LaunchConfiguration("vocabulary"), LaunchConfiguration("settings")],
        remappings=[("camera/rgb", "/camera_front/image"), ("camera/depth", "/camera_front/depth/image")],
        output="screen"
    )

    ld = LaunchDescription([vocabulary, settings, orb_slam])

    return ld
