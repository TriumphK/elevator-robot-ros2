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

"""
    三层楼加一部电梯, 带一位代按电梯的调度员和两位乘客
    ---传感器数据经过 sensor_fault_node 再发给机器人, 可以随时让某个传感器出故障
"""

def generate_launch_description():
    # param
    x_pos = DeclareLaunchArgument(name="x_pos", default_value="0.0")
    y_pos = DeclareLaunchArgument(name="y_pos", default_value="0.0")
    z_pos = DeclareLaunchArgument(name="z_pos", default_value="0.07")
    gui = DeclareLaunchArgument(name="gui", default_value="true")
    camera_rate = DeclareLaunchArgument(name="camera_rate", default_value="5", description="相机帧率, 电脑慢就调小")
    attendant = DeclareLaunchArgument(name="attendant", default_value="true", description="是否启动代按电梯的调度员")
    passengers = DeclareLaunchArgument(name="passengers", default_value="true", description="乘客会不会走动")

    gz_world = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(get_package_share_directory("xju_simu"), "launch", "gz_world_launch.py")
        ),
        launch_arguments=[
            ("world", "elevator.sdf"),
            ("bridge_config", "bridge_elevator.yaml"),
            ("gui_config", os.path.join(get_package_share_directory("xju_simu"), "config", "elevator_gui.config")),
            # 图像超过 0.5 MB, 默认的 DDS 设置容易丢。标签比较大, 480 x 270 就够看清。加一点噪声, 和真的相机一样
            ("model_args", ["camera_width:=480 camera_height:=270 camera_noise:=0.007 camera_rate:=", LaunchConfiguration("camera_rate")]),
            ("x_pos", LaunchConfiguration("x_pos")),
            ("y_pos", LaunchConfiguration("y_pos")),
            ("z_pos", LaunchConfiguration("z_pos")),
            ("gui", LaunchConfiguration("gui"))
        ]
    )

    # 相机图像大, 单独桥接, 不拖慢激光和 IMU
    camera_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="camera_bridge",
        parameters=[{"config_file": os.path.join(get_package_share_directory("xju_simu"), "config", "bridge_elevator_camera.yaml"),
                     "use_sim_time": True}],
        output="screen"
    )
    # 故障注入
    sensor_fault = Node(
        package="xju_simu",
        executable="sensor_fault_node",
        parameters=[{"use_sim_time": True}],
        output="screen"
    )
    # 调度员
    attendant_node = Node(
        package="xju_simu",
        executable="elevator_attendant_node",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("attendant")),
        output="screen"
    )
    # 乘客, 通过 set_pose 服务移动模型
    set_pose_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="set_pose_bridge",
        arguments=["/world/default/set_pose@ros_gz_interfaces/srv/SetEntityPose"],
        condition=IfCondition(LaunchConfiguration("passengers"))
    )
    passenger_node = Node(
        package="xju_simu",
        executable="elevator_passenger_node",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("passengers")),
        output="screen"
    )

    ld = LaunchDescription([x_pos, y_pos, z_pos, gui, camera_rate, attendant, passengers,
                            gz_world, camera_bridge, sensor_fault, attendant_node, set_pose_bridge, passenger_node])

    return ld
