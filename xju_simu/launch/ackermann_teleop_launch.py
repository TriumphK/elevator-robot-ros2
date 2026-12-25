import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 键盘遥控窗口, 阿克曼和三轮车共用
    teleop = Node(
        package="xju_simu",
        executable="ackermann_teleop.py",
        name="ackermann_teleop",
        parameters=[os.path.join(get_package_share_directory("xju_simu"), "config", "ackermann_teleop.yaml")],
        output="screen"
    )

    ld = LaunchDescription([teleop])

    return ld
