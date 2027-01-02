import os
from launch import LaunchDescription
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
# 文件包含相关
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    localization = DeclareLaunchArgument(name="localization", default_value="2d", description="2d / 3d / none")
    map_yaml = DeclareLaunchArgument(name="map", default_value="simple.yaml", description="xju_slam/map 目录下的文件名, 或者完整路径")
    controller = DeclareLaunchArgument(name="controller", default_value="teb", description="局部规划, xju_pnc/config/controllers 目录下的文件名")
    planner = DeclareLaunchArgument(name="planner", default_value="navfn", description="全局规划, xju_pnc/config/planners 目录下的文件名")
    rviz = DeclareLaunchArgument(name="rviz", default_value="true")

    # 导航 + 状态机 + 禁行区 + 覆盖规划, 对应原来的 move_base_flex.launch
    navigation = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(get_package_share_directory("xju_pnc"), "launch", "navigation_launch.py")
        ),
        launch_arguments=[
            ("use_sim_time", LaunchConfiguration("use_sim_time")),
            ("localization", LaunchConfiguration("localization")),
            ("map", LaunchConfiguration("map")),
            ("controller", LaunchConfiguration("controller")),
            ("planner", LaunchConfiguration("planner")),
            ("rviz", LaunchConfiguration("rviz"))
        ]
    )

    ld = LaunchDescription([use_sim_time, localization, map_yaml, controller, planner, rviz, navigation])

    return ld
