import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    slam_dir = get_package_share_directory("xju_slam")
    config = os.path.join(slam_dir, "config", "rtabmap.yaml")

    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    rviz = DeclareLaunchArgument(name="rviz", default_value="true")
    rtabmap_viz = DeclareLaunchArgument(name="rtabmap_viz", default_value="false")
    localization = DeclareLaunchArgument(name="localization", default_value="false", description="true 时只定位不建图")

    camera_remap = [
        ("rgb/image", "/camera_front/image"),
        ("depth/image", "/camera_front/depth/image"),
        ("rgb/camera_info", "/camera_front/camera_info")
    ]

    # 建图: -d 每次启动都清空上次的数据库
    mapping_node = Node(
        package="rtabmap_slam",
        executable="rtabmap",
        namespace="rtabmap",
        arguments=["-d"],
        parameters=[config, {"use_sim_time": LaunchConfiguration("use_sim_time")}],
        remappings=camera_remap + [("scan", "/scan"), ("odom", "/odom")],
        condition=UnlessCondition(LaunchConfiguration("localization")),
        output="screen"
    )
    # 定位: 用上次建好的数据库
    localization_node = Node(
        package="rtabmap_slam",
        executable="rtabmap",
        namespace="rtabmap",
        parameters=[config, {"use_sim_time": LaunchConfiguration("use_sim_time"),
                             "Mem/IncrementalMemory": "false", "Mem/InitWMWithAllNodes": "true"}],
        remappings=camera_remap + [("scan", "/scan"), ("odom", "/odom")],
        condition=IfCondition(LaunchConfiguration("localization")),
        output="screen"
    )

    viz_node = Node(
        package="rtabmap_viz",
        executable="rtabmap_viz",
        namespace="rtabmap",
        parameters=[config, {"use_sim_time": LaunchConfiguration("use_sim_time")}],
        remappings=camera_remap + [("scan", "/scan"), ("odom", "/odom")],
        condition=IfCondition(LaunchConfiguration("rtabmap_viz")),
        output="screen"
    )
    # 当前帧彩色点云, 给 RViz 看
    cloud_node = Node(
        package="rtabmap_util",
        executable="point_cloud_xyzrgb",
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time"), "voxel_size": 0.01, "approx_sync": True}],
        remappings=camera_remap + [("cloud", "voxel_cloud")]
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(slam_dir, "rviz", "xju_rtabmap.rviz")],
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        condition=IfCondition(LaunchConfiguration("rviz"))
    )

    ld = LaunchDescription([use_sim_time, rviz, rtabmap_viz, localization,
                            mapping_node, localization_node, viz_node, cloud_node, rviz_node])

    return ld
