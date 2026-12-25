from launch import LaunchDescription
from launch_ros.actions import Node
# 事件相关
from launch.event_handlers import OnProcessExit
from launch.actions import RegisterEventHandler

"""
    阿克曼小车的控制部分
    ---controller_manager 由 Gazebo 里的 gz_ros2_control 插件启动, 这里只加载控制器
    ---先加载 joint_state_broadcaster, 再加载速度和转角控制器
"""

def generate_launch_description():
    # 控制器
    joint_state_broadcaster = Node(package="controller_manager", executable="spawner",
                                   arguments=["joint_state_broadcaster"], output="screen")
    drive_controllers = Node(package="controller_manager", executable="spawner",
                             arguments=["wheel_velocity_controller", "steering_position_controller"], output="screen")
    load_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=drive_controllers
        )
    )

    # cmd_vel -> AckermannDriveStamped -> 控制器
    twist_to_ackermann = Node(package="xju_simu", executable="twist_to_ackermann",
                              parameters=[{"use_sim_time": True, "wheelbase": 0.26}])
    servo_commands = Node(package="xju_simu", executable="servo_commands",
                          parameters=[{"use_sim_time": True, "drive_type": "ackermann"}], output="screen")

    ld = LaunchDescription([joint_state_broadcaster, load_event, twist_to_ackermann, servo_commands])

    return ld
