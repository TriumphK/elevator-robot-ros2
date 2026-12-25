import os
from launch import LaunchDescription
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
# 文件包含相关
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

"""
    行人跟踪: 三维定位 + 感知, 只保留人大小的物体
    ---原来用的 hdl_people_tracking 只有 ROS 1 版本, 这里用 perception_node 加尺寸限制代替
"""

def generate_launch_description():
    perception_dir = get_package_share_directory("xju_perception")

    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    rviz = DeclareLaunchArgument(name="rviz", default_value="true")

    # 定位。放进 GroupAction, 传给它的 rviz 参数只在组里生效
    localization = GroupAction(
        actions=[IncludeLaunchDescription(
            launch_description_source=PythonLaunchDescriptionSource(
                launch_file_path=os.path.join(get_package_share_directory("xju_slam"), "launch", "lidar_localization_launch.py")
            ),
            launch_arguments=[("use_sim_time", LaunchConfiguration("use_sim_time")), ("rviz", "false")]
        )]
    )
    perception = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(perception_dir, "launch", "perception_launch.py")
        ),
        launch_arguments=[
            ("use_sim_time", LaunchConfiguration("use_sim_time")),
            ("params_file", os.path.join(perception_dir, "config", "people.yaml")),
            ("rviz", LaunchConfiguration("rviz"))
        ]
    )

    ld = LaunchDescription([use_sim_time, rviz, localization, perception])

    return ld
