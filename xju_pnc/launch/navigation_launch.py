import os
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
# 文件包含相关
from launch.actions import GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

"""
    所有导航启动文件共用的部分: 定位 + Nav2 + 任务节点 + rviz
    ---局部规划用 controller 选, 全局规划用 planner 选, 每种一个参数文件, 放在 config 的 controllers、planners 目录里
    ---不同车型用 vehicle_params 叠加不同的参数文件
"""

def get_names(folder):
    """目录里有哪些规划器可以选, 名字就是文件名"""
    return sorted(name[:-len(".yaml")] for name in os.listdir(folder) if name.endswith(".yaml"))

def merge(base, extra):
    """extra 里写了的覆盖 base"""
    for key, value in extra.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)
        else:
            base[key] = value
    return base

def read_params(files, server):
    """几个参数文件依次叠加以后, 某个节点的参数"""
    params = {}
    for file_path in files:
        with open(file_path, encoding="utf-8") as file:
            merge(params, (yaml.safe_load(file) or {}).get(server, {}).get("ros__parameters", {}))
    return params

def get_spares(names, folder, server, plugin_list, main_name, files, overlays):
    """
    备用的规划器也装上, 名字就是文件名, 运行中往选择话题发它的名字就换过去
    ---main_name 是正在用的那一个的名字。车型文件里给它改的速度等, 备用的也要跟着改
    """
    if not names:
        return {}
    params = {name: read_params([os.path.join(folder, name + ".yaml")] + overlays, server)[main_name] for name in names}
    params[plugin_list] = read_params(files, server)[plugin_list] + names
    return params

def generate_launch_description():
    pnc_dir = get_package_share_directory("xju_pnc")
    config_dir = os.path.join(pnc_dir, "config")
    controller_dir = os.path.join(config_dir, "controllers")
    planner_dir = os.path.join(config_dir, "planners")
    slam_dir = get_package_share_directory("xju_slam")

    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    localization = DeclareLaunchArgument(name="localization", default_value="2d", description="2d / 3d / none, none 表示定位已经在别处启动")
    map_yaml = DeclareLaunchArgument(name="map", default_value="simple.yaml", description="xju_slam/map 目录下的文件名, 或者完整路径")
    controller = DeclareLaunchArgument(name="controller", default_value="teb", choices=get_names(controller_dir), description="局部规划")
    planner = DeclareLaunchArgument(name="planner", default_value="navfn", choices=get_names(planner_dir), description="全局规划")
    spare_controllers = DeclareLaunchArgument(name="spare_controllers", default_value="", description="另外再装上哪几种局部规划, 空格分开, 运行中往 /controller_selector 发名字就换过去")
    spare_planners = DeclareLaunchArgument(name="spare_planners", default_value="", description="另外再装上哪几种全局规划, 空格分开, 运行中往 /planner_selector 发名字就换过去")
    vehicle_params = DeclareLaunchArgument(name="vehicle_params", default_value="", description="config 目录下的车型参数, 或者完整路径, 不写就是差速小车")
    planner_params = DeclareLaunchArgument(name="planner_params", default_value="", description="自己的参数文件, 写完整路径, 最后加载")
    behavior_tree = DeclareLaunchArgument(name="behavior_tree", default_value="navigate_to_pose.xml", description="behavior_trees 目录下的文件名")
    tasks = DeclareLaunchArgument(name="tasks", default_value="true", description="是否启动状态机、禁行区桥接、覆盖规划")
    cmd_vel_topic = DeclareLaunchArgument(name="cmd_vel_topic", default_value="cmd_vel")
    odom_topic = DeclareLaunchArgument(name="odom_topic", default_value="odom")
    rviz = DeclareLaunchArgument(name="rviz", default_value="true")
    rviz_config = DeclareLaunchArgument(name="rviz_config", default_value="nav2_task.rviz")

    sim_time = {"use_sim_time": LaunchConfiguration("use_sim_time")}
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

    def launch_nav2(context):
        """要先知道用哪几个参数文件, 备用的规划器还要读出来再改, 所以 Nav2 的节点放在函数里启动"""
        def get(name):
            return LaunchConfiguration(name).perform(context)

        # 后面的参数文件覆盖前面的
        controller_file = os.path.join(controller_dir, get("controller") + ".yaml")
        planner_file = os.path.join(planner_dir, get("planner") + ".yaml")
        overlays = [os.path.join(config_dir, get(name)) for name in ("vehicle_params", "planner_params") if get(name)]
        files = [os.path.join(config_dir, "nav2.yaml"), controller_file, planner_file] + overlays
        nav2_params = files + [sim_time]

        controller_server = Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            parameters=nav2_params + [get_spares(get("spare_controllers").split(), controller_dir, "controller_server", "controller_plugins", "FollowPath", files, overlays)],
            remappings=[vel_remap, odom_remap],
            output="screen"
        )
        planner_server = Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            parameters=nav2_params + [get_spares(get("spare_planners").split(), planner_dir, "planner_server", "planner_plugins", "GridBased", files, overlays),
                                      {name + ".lattice_filepath": os.path.join(config_dir, "xjureso005.json") for name in ("GridBased", "lattice")}],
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
        return [controller_server, planner_server, behavior_server, velocity_smoother, bt_navigator, manager]

    nav2 = OpaqueFunction(function=launch_nav2)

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

    ld = LaunchDescription([use_sim_time, localization, map_yaml, controller, planner, spare_controllers, spare_planners, vehicle_params, planner_params,
                            behavior_tree, tasks, cmd_vel_topic, odom_topic, rviz, rviz_config,
                            localization_2d, localization_3d, nav2,
                            nav2_bridge, state_machine, coverage, rviz_node])

    return ld
