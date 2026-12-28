from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("device", default_value="/dev/video0"),
        DeclareLaunchArgument("width", default_value="640"),
        DeclareLaunchArgument("height", default_value="480"),
        DeclareLaunchArgument("fps", default_value="30"),
        DeclareLaunchArgument("camera_info_url", default_value=""),
        DeclareLaunchArgument("use_sim_pose", default_value="false"),
        DeclareLaunchArgument("reconstruction_mode", default_value="proxy"),
        Node(
            package="v4l2_camera",
            executable="v4l2_camera_node",
            name="skyforge_rgb_camera",
            output="screen",
            parameters=[{
                "video_device": LaunchConfiguration("device"),
                "image_size": [
                    ParameterValue(LaunchConfiguration("width"), value_type=int),
                    ParameterValue(LaunchConfiguration("height"), value_type=int),
                ],
                "output_encoding": "rgb8",
                "camera_info_url": LaunchConfiguration("camera_info_url"),
                "time_per_frame": [1, ParameterValue(LaunchConfiguration("fps"), value_type=int)],
            }],
            remappings=[
                ("image_raw", "/skyforge/camera/image_raw"),
                ("camera_info", "/skyforge/camera/camera_info"),
            ],
        ),
        Node(
            package="skyforge_ros2",
            executable="skyforge_sim_node",
            name="skyforge_simulated_pose",
            output="screen",
            condition=IfCondition(LaunchConfiguration("use_sim_pose")),
            parameters=[{"autostart": True}],
        ),
        Node(
            package="skyforge_ros2",
            executable="skyforge_reconstruction_node",
            name="skyforge_online_reconstruction",
            output="screen",
            parameters=[{
                "frame_dir": "outputs/real_camera_frames",
                "ply_path": "outputs/real_camera_reconstruction.ply",
                "every_n_frames": 12,
                "reconstruction_mode": LaunchConfiguration("reconstruction_mode"),
            }],
        ),
    ])
