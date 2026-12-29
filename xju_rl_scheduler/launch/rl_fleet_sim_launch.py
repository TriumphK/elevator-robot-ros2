import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

"""
    三台虚拟的机器人在五层楼里工作一天, 由强化学习派活, 不用 Gazebo, 十几分钟跑完
    ---和 xju_scheduler 的 fleet_sim_launch.py 一样, 只是换了派活的办法, 同一个 seed 就是同一天, 可以拿来比
"""

def generate_launch_description():
    # param
    params_file = DeclareLaunchArgument(name="params_file", default_value=os.path.join(get_package_share_directory("xju_scheduler"), "config", "fleet_sim.yaml"))
    policy_file = DeclareLaunchArgument(name="policy_file", default_value="rl_v2.txt", description="网络文件, 默认在 config 下面找, 也可以写完整路径")
    speed = DeclareLaunchArgument(name="speed", default_value="60.0", description="比真的快多少倍")
    seed = DeclareLaunchArgument(name="seed", default_value="1", description="换一个数就是另外一天")
    tasks = DeclareLaunchArgument(name="tasks", default_value="180.0", description="平均一天多少件任务")
    robot_limit = DeclareLaunchArgument(name="robot_limit", default_value="1", description="一趟电梯最多坐几台机器人")

    fleet_sim = Node(
        package="xju_scheduler",
        executable="fleet_sim_node",
        parameters=[LaunchConfiguration("params_file"), {"speed": LaunchConfiguration("speed"), "seed": LaunchConfiguration("seed"), "tasks": LaunchConfiguration("tasks"), "lift.robot_limit": LaunchConfiguration("robot_limit")}],
        output="screen"
    )
    scheduler = Node(
        package="xju_rl_scheduler",
        executable="rl_scheduler_node",
        parameters=[LaunchConfiguration("params_file"), {"use_sim_time": True, "policy_file": LaunchConfiguration("policy_file"), "lift.robot_limit": LaunchConfiguration("robot_limit")}],
        output="screen"
    )

    ld = LaunchDescription([params_file, policy_file, speed, seed, tasks, robot_limit, fleet_sim, scheduler])

    return ld
