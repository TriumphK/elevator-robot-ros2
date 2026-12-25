import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

"""
    在已经启动的仿真里放三个会动的障碍物: 方块、圆柱、球
"""

def generate_launch_description():
    models_dir = os.path.join(get_package_share_directory("xju_simu"), "models")

    # param
    move = DeclareLaunchArgument(name="range", default_value="5.0", description="沿 x 方向在正负 range 米之间来回走")

    # 起始位置和 dynamic_objects_control_node 里的一致
    spawn_nodes = [
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=["-world", "default", "-name", name, "-file", os.path.join(models_dir, name, "model.sdf"), "-x", "-5.0", "-y", y, "-z", "0.5"],
            output="screen"
        )
        for name, y in [("unit_box", "2.0"), ("unit_cylinder", "-3.0"), ("unit_sphere", "-5.0")]
    ]

    # 移动模型的服务
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="set_pose_bridge",
        arguments=["/world/default/set_pose@ros_gz_interfaces/srv/SetEntityPose"],
        output="screen"
    )
    control = Node(
        package="xju_pnc",
        executable="dynamic_objects_control_node",
        parameters=[{"use_sim_time": True, "world": "default", "range": LaunchConfiguration("range")}],
        output="screen"
    )

    ld = LaunchDescription([move, *spawn_nodes, bridge, control])

    return ld
