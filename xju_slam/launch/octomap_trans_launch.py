from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # param
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    cloud_topic = DeclareLaunchArgument(name="cloud_topic", default_value="/amcl3d_node/map_point_cloud", description="三维地图点云")

    # 三维点云 -> 八叉树 -> 投影成二维地图 projected_map
    octomap = Node(
        package="octomap_server",
        executable="octomap_server_node",
        name="octomap_server",
        parameters=[{
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "resolution": 0.05,
            "frame_id": "map",
            "sensor_model.max_range": -1.0,    # 负数表示不限制
            "latch": True,
            "point_cloud_min_z": 0.1,
            "point_cloud_max_z": 0.7
        }],
        remappings=[("cloud_in", LaunchConfiguration("cloud_topic"))],
        output="screen"
    )

    ld = LaunchDescription([use_sim_time, cloud_topic, octomap])

    return ld
