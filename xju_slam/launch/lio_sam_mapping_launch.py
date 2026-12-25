import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
# 文件包含相关
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    slam_dir = get_package_share_directory("xju_slam")

    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    params_file = DeclareLaunchArgument(name="params_file", default_value=os.path.join(slam_dir, "config", "lio_sam.yaml"))
    navsat = DeclareLaunchArgument(name="navsat", default_value="false", description="有 GPS 时设成 true")
    rviz = DeclareLaunchArgument(name="rviz", default_value="true")

    # LIO-SAM 的四个节点, 都用同一份参数
    lio_nodes = [
        Node(
            package="lio_sam",
            executable=executable,
            name=executable,
            parameters=[LaunchConfiguration("params_file"), {"use_sim_time": LaunchConfiguration("use_sim_time")}],
            output="screen"
        )
        for executable in ["lio_sam_imuPreintegration", "lio_sam_imageProjection", "lio_sam_featureExtraction", "lio_sam_mapOptimization"]
    ]

    # LIO-SAM 自己发布 lio_odom -> lio_base, 和 Gazebo 的 odom -> base_link 分开
    map_to_odom = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="map_to_lio_odom",
        arguments=["--frame-id", "map", "--child-frame-id", "lio_odom"]
    )
    # 顶部激光在车上的安装位置
    base_to_lidar = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="lio_base_to_lidar",
        arguments=["--x", "0.1", "--z", "0.61", "--frame-id", "lio_base", "--child-frame-id", "lio_lidar"]
    )

    navsat_nodes = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(slam_dir, "launch", "module_navsat_launch.py")
        ),
        launch_arguments=[("use_sim_time", LaunchConfiguration("use_sim_time"))],
        condition=IfCondition(LaunchConfiguration("navsat"))
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(get_package_share_directory("lio_sam"), "config", "rviz2.rviz")],
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        condition=IfCondition(LaunchConfiguration("rviz"))
    )

    ld = LaunchDescription([use_sim_time, params_file, navsat, rviz, map_to_odom, base_to_lidar, *lio_nodes, navsat_nodes, rviz_node])

    return ld
