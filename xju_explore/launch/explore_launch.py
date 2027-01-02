import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
# 文件包含相关
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    explore_dir = get_package_share_directory("xju_explore")

    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    controller = DeclareLaunchArgument(name="controller", default_value="teb", description="局部规划, xju_pnc/config/controllers 目录下的文件名")
    planner = DeclareLaunchArgument(name="planner", default_value="navfn", description="全局规划, xju_pnc/config/planners 目录下的文件名")
    rviz = DeclareLaunchArgument(name="rviz", default_value="true")
    frontier_reso = DeclareLaunchArgument(name="frontier_reso", default_value="2.0", description="去过的边界点周围这么大范围内不再去, 单位 m")

    # 建图。放进 GroupAction, 传给它的 rviz 参数只在组里生效
    carto = GroupAction(
        actions=[IncludeLaunchDescription(
            launch_description_source=PythonLaunchDescriptionSource(
                launch_file_path=os.path.join(get_package_share_directory("xju_slam"), "launch", "carto_launch.py")
            ),
            launch_arguments=[("use_sim_time", LaunchConfiguration("use_sim_time")), ("rviz", "false")]
        )]
    )

    # 导航, 参数用 explore.yaml 叠加
    navigation = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(get_package_share_directory("xju_pnc"), "launch", "navigation_launch.py")
        ),
        launch_arguments=[
            ("use_sim_time", LaunchConfiguration("use_sim_time")),
            ("localization", "none"),
            ("controller", LaunchConfiguration("controller")),
            ("planner", LaunchConfiguration("planner")),
            ("tasks", "false"),
            ("vehicle_params", os.path.join(explore_dir, "config", "explore.yaml")),
            ("rviz", LaunchConfiguration("rviz")),
            ("rviz_config", os.path.join(explore_dir, "rviz", "explore.rviz"))
        ]
    )

    # 探索, 转圈的速度也先经过 velocity_smoother
    explore = Node(
        package="xju_explore",
        executable="explore_node",
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time"), "frontier_reso": LaunchConfiguration("frontier_reso")}],
        remappings=[("cmd_vel", "cmd_vel_nav")],
        output="screen"
    )

    ld = LaunchDescription([use_sim_time, controller, planner, rviz, frontier_reso, carto, navigation, explore])

    return ld
