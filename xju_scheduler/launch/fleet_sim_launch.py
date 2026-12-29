import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

"""
    三台虚拟的机器人在五层楼里工作一天, 不用 Gazebo, 十几分钟跑完, 用来试调度
"""

def generate_launch_description():
    # param
    params_file = DeclareLaunchArgument(name="params_file", default_value=os.path.join(get_package_share_directory("xju_scheduler"), "config", "fleet_sim.yaml"))
    policy = DeclareLaunchArgument(name="policy", default_value="rule", description="派活的办法, rule 是规则, net 是训练出来的网络")
    policy_file = DeclareLaunchArgument(name="policy_file", default_value="policy.txt", description="网络文件, 默认在 config 下面找, 也可以写完整路径")
    speed = DeclareLaunchArgument(name="speed", default_value="60.0", description="比真的快多少倍")
    seed = DeclareLaunchArgument(name="seed", default_value="1", description="换一个数就是另外一天")
    tasks = DeclareLaunchArgument(name="tasks", default_value="180.0", description="平均一天多少件任务")

    fleet_sim = Node(
        package="xju_scheduler",
        executable="fleet_sim_node",
        parameters=[LaunchConfiguration("params_file"), {"speed": LaunchConfiguration("speed"), "seed": LaunchConfiguration("seed"), "tasks": LaunchConfiguration("tasks")}],
        output="screen"
    )
    scheduler = Node(
        package="xju_scheduler",
        executable="task_scheduler_node",
        parameters=[LaunchConfiguration("params_file"), {"use_sim_time": True, "policy": LaunchConfiguration("policy"), "policy_file": LaunchConfiguration("policy_file")}],
        output="screen"
    )

    ld = LaunchDescription([params_file, policy, policy_file, speed, seed, tasks, fleet_sim, scheduler])

    return ld
