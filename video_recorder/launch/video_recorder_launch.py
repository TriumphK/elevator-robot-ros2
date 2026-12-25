from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    # param
    video_duration = DeclareLaunchArgument(name="video_duration", default_value="30", description="每段视频的时长, 单位 s")
    video_fps = DeclareLaunchArgument(name="video_fps", default_value="10.0")
    save_dir = DeclareLaunchArgument(name="save_dir", default_value="", description="保存目录, 留空时是 ~/xju_data/video")
    image_topic = DeclareLaunchArgument(name="image_topic", default_value="/camera_front/image")
    reliable = DeclareLaunchArgument(name="reliable", default_value="true", description="相机驱动按 best effort 发布时设成 false")

    recorder = Node(
        package="video_recorder",
        executable="video_recorder",
        parameters=[{
            "video_duration": ParameterValue(LaunchConfiguration("video_duration"), value_type=int),
            "video_fps": ParameterValue(LaunchConfiguration("video_fps"), value_type=float),
            "save_dir": ParameterValue(LaunchConfiguration("save_dir"), value_type=str),
            "reliable": ParameterValue(LaunchConfiguration("reliable"), value_type=bool)
        }],
        remappings=[("camera_front/image", LaunchConfiguration("image_topic")), ("odom", "/odom")],
        output="screen"
    )

    ld = LaunchDescription([video_duration, video_fps, save_dir, image_topic, reliable, recorder])

    return ld
