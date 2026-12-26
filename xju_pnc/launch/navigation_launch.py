import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
# 文件包含相关
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

"""
    所有导航启动文件共用的部分: 定位 + Nav2 + 任务节点 + rviz
    ---不同车型、不同规划器用 vehicle_params、planner_params 叠加不同的参数文件
"""

def generate_launch_description():
    pnc_dir = get_package_share_directory("xju_pnc")
    slam_dir = get_package_share_directory("xju_slam")

    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    localization = DeclareLaunchArgument(name="localization", default_value="2d", description="2d / 3d / none, none 表示定位已经在别处启动")
    map_yaml = DeclareLaunchArgument(name="map", default_value="simple.yaml", description="xju_slam/map 目录下的文件名, 或者完整路径")
    vehicle_params = DeclareLaunchArgument(name="vehicle_params", default_value="nav2.yaml", description="config 目录下的车型参数")
    # 默认和 vehicle_params 相同, 等于不叠加。写成 nav2.yaml 的话, 它最后加载, 会把 vehicle_params 里的改动又盖掉
    planner_params = DeclareLaunchArgument(name="planner_params", default_value=LaunchConfiguration("vehicle_params"), description="config 目录下的规划器参数")
    behavior_tree = DeclareLaunchArgument(name="behavior_tree", default_value="navigate_to_pose.xml", description="behavior_trees 目录下的文件名")
    tasks = DeclareLaunchArgument(name="tasks", default_value="true", description="是否启动状态机、禁行区桥接、覆盖规划")
    cmd_vel_topic = DeclareLaunchArgument(name="cmd_vel_topic", default_value="cmd_vel")
    odom_topic = DeclareLaunchArgument(name="odom_topic", default_value="odom")
    rviz = DeclareLaunchArgument(name="rviz", default_value="true")
    rviz_config = DeclareLaunchArgument(name="rviz_config", default_value="nav2_task.rviz")

    sim_time = {"use_sim_time": LaunchConfiguration("use_sim_time")}
    # 后面的参数文件覆盖前面的
    nav2_params = [
        os.path.join(pnc_dir, "config", "nav2.yaml"),
        PathJoinSubstitution([pnc_dir, "config", LaunchConfiguration("vehicle_params")]),
        PathJoinSubstitution([pnc_dir, "config", LaunchConfiguration("planner_params")]),
        sim_time
    ]
    odom_remap = ("odom", LaunchConfiguration("odom_topic"))
    # 控制器、恢复行为、状态机的速度都先经过 velocity_smoother
    vel_remap = ("cmd_vel", "cmd_vel_nav")

    # 定位。包含时传的参数会改掉外面的同名参数(这里是 rviz), 所以放进 GroupAction, 只在组里生效
    localization_2d = GroupAction(
        actions=[IncludeLaunchDescription(
            launch_description_source=PythonLaunchDescriptionSource(
                launch_file_path=os.path.join(slam_dir, "launch", "localization_launch.py")
            ),
            launch_arguments=[("map", LaunchConfiguration("map")), ("rviz", "false"), ("use_sim_time", LaunchConfiguration("use_sim_time"))]
        )],
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration("localization"), "' == '2d'"]))
    )
    localization_3d = GroupAction(
        actions=[IncludeLaunchDescription(
            launch_description_source=PythonLaunchDescriptionSource(
                launch_file_path=os.path.join(slam_dir, "launch", "localization_3d_launch.py")
            ),
            launch_arguments=[("rviz", "false"), ("use_sim_time", LaunchConfiguration("use_sim_time"))]
        )],
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration("localization"), "' == '3d'"]))
    )

    # nav2
    controller_server = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        parameters=nav2_params,
        remappings=[vel_remap, odom_remap],
        output="screen"
    )
    planner_server = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        parameters=nav2_params + [{"GridBased.lattice_filepath": os.path.join(pnc_dir, "config", "xjureso005.json")}],
        output="screen"
    )
    behavior_server = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        parameters=nav2_params,
        remappings=[vel_remap],
        output="screen"
    )
    velocity_smoother = Node(
        package="nav2_velocity_smoother",
        executable="velocity_smoother",
        name="velocity_smoother",
        parameters=nav2_params,
        remappings=[vel_remap, ("cmd_vel_smoothed", LaunchConfiguration("cmd_vel_topic")), odom_remap],
        output="screen"
    )
    bt_navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        parameters=nav2_params + [{"default_nav_to_pose_bt_xml": PathJoinSubstitution([pnc_dir, "behavior_trees", LaunchConfiguration("behavior_tree")])}],
        remappings=[odom_remap],
        output="screen"
    )
    manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        parameters=[sim_time, {
            "autostart": True,
            "node_names": ["controller_server", "planner_server", "behavior_server", "velocity_smoother", "bt_navigator"]
        }],
        output="screen"
    )

    # 禁行区桥接
    nav2_bridge = Node(
        package="xju_pnc",
        executable="nav2_bridge_node",
        parameters=[sim_time],
        condition=IfCondition(LaunchConfiguration("tasks")),
        output="screen"
    )
    # 状态机, 跟线用 TrackPath 控制器
    state_machine = Node(
        package="xju_pnc",
        executable="state_machine_node",
        parameters=[sim_time, {"controller_id": "TrackPath"}],
        remappings=[vel_remap],
        condition=IfCondition(LaunchConfiguration("tasks")),
        output="screen"
    )
    # 覆盖规划
    coverage = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(get_package_share_directory("coverage_path_planner"), "launch", "path_planning_launch.py")
        ),
        launch_arguments=[("use_sim_time", LaunchConfiguration("use_sim_time"))],
        condition=IfCondition(LaunchConfiguration("tasks"))
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", PathJoinSubstitution([pnc_dir, "rviz", LaunchConfiguration("rviz_config")])],
        parameters=[sim_time],
        condition=IfCondition(LaunchConfiguration("rviz"))
    )

    ld = LaunchDescription([use_sim_time, localization, map_yaml, vehicle_params, planner_params, behavior_tree, tasks, cmd_vel_topic, odom_topic, rviz, rviz_config,
                            localization_2d, localization_3d,
                            controller_server, planner_server, behavior_server, velocity_smoother, bt_navigator, manager,
                            nav2_bridge, state_machine, coverage, rviz_node])

    return ld
