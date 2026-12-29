import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

"""
    给机器人派活、安排充电, 配合 xju_elevator 的 elevator_launch.py 使用
    ---sim_battery:=true 时另外启动一块仿真的电池, 真的机器人自己发布 battery_state 就不用它
"""

def generate_launch_description():
    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    building_file = DeclareLaunchArgument(name="building_file", default_value=os.path.join(get_package_share_directory("xju_elevator"), "config", "elevator.yaml"), description="楼层和电梯的配置")
    params_file = DeclareLaunchArgument(name="params_file", default_value=os.path.join(get_package_share_directory("xju_scheduler"), "config", "scheduler.yaml"), description="机器人、充电桩和派活的配置")
    policy = DeclareLaunchArgument(name="policy", default_value="rule", description="派活的办法, rule 是规则, net 是训练出来的网络")
    policy_file = DeclareLaunchArgument(name="policy_file", default_value="policy.txt", description="网络文件, 默认在 config 下面找, 也可以写完整路径")
    clock_start = DeclareLaunchArgument(name="clock_start", default_value="-1.0", description="仿真时刻 0 当作几点, 小于 0 用电脑的时间")
    sim_battery = DeclareLaunchArgument(name="sim_battery", default_value="false", description="是否启动仿真的电池")
    battery_faster = DeclareLaunchArgument(name="battery_faster", default_value="1.0", description="仿真的电池, 耗电和充电比真的快多少倍")

    # 调度估算耗电时, 也要知道仿真的电池快多少倍
    params = [LaunchConfiguration("building_file"), LaunchConfiguration("params_file"), {"use_sim_time": LaunchConfiguration("use_sim_time"), "faster": LaunchConfiguration("battery_faster")}]

    scheduler = Node(
        package="xju_scheduler",
        executable="task_scheduler_node",
        parameters=params + [{"policy": LaunchConfiguration("policy"), "policy_file": LaunchConfiguration("policy_file"), "clock_start": LaunchConfiguration("clock_start")}],
        output="screen"
    )
    battery = Node(
        package="xju_simu",
        executable="battery_sim_node",
        parameters=params,
        condition=IfCondition(LaunchConfiguration("sim_battery")),
        output="screen"
    )

    ld = LaunchDescription([use_sim_time, building_file, params_file, policy, policy_file, clock_start, sim_battery, battery_faster, scheduler, battery])

    return ld
