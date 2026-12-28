from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from pathlib import Path


def generate_launch_description():
    package_dir = Path(get_package_share_directory("skyforge_ros2"))
    world = str(package_dir / "worlds" / "skyforge_world.sdf")
    gazebo_launch = Path(get_package_share_directory("ros_gz_sim")) / "launch" / "gz_sim.launch.py"
    return LaunchDescription([
        DeclareLaunchArgument("method", default_value="orbit"),
        DeclareLaunchArgument("speed", default_value="2.0"),
        DeclareLaunchArgument("avoid_obstacles", default_value="false"),
        DeclareLaunchArgument("reconstruction_mode", default_value="proxy"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("record_video", default_value="false"),
        DeclareLaunchArgument("video_path", default_value="outputs/skyforge_gazebo_camera.mp4"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo_launch)),
            launch_arguments={"gz_args": ["-r ", world]}.items(),
            condition=UnlessCondition(LaunchConfiguration("headless")),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo_launch)),
            launch_arguments={"gz_args": ["-s -r ", world]}.items(),
            condition=IfCondition(LaunchConfiguration("headless")),
        ),
        Node(
            package="skyforge_ros2",
            executable="skyforge_sim_node",
            name="skyforge_simulation",
            output="screen",
            parameters=[{
                "method": LaunchConfiguration("method"),
                "speed": LaunchConfiguration("speed"),
                "avoid_obstacles": LaunchConfiguration("avoid_obstacles"),
                "capture_dir": "outputs/ros2_frames",
                "autostart": True,
                "gazebo_control": True,
                "gazebo_entity_name": "skyforge_uav",
                "camera_look_at_target": True,
                "use_sim_time": True,
            }],
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="skyforge_camera_bridge",
            output="screen",
            parameters=[{"use_sim_time": True}],
            arguments=[
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                "/skyforge/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                "/skyforge/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                "/world/skyforge_world/set_pose@ros_gz_interfaces/srv/SetEntityPose",
            ],
        ),
        Node(
            package="skyforge_ros2",
            executable="skyforge_reconstruction_node",
            name="skyforge_online_reconstruction",
            output="screen",
            parameters=[{
                "frame_dir": "outputs/ros2_frames",
                "ply_path": "outputs/ros2_reconstruction.ply",
                "every_n_frames": 12,
                "reconstruction_mode": LaunchConfiguration("reconstruction_mode"),
                "use_sim_time": True,
            }],
        ),
        Node(
            package="skyforge_ros2",
            executable="skyforge_rgb_video",
            name="skyforge_rgb_video_recorder",
            output="screen",
            condition=IfCondition(LaunchConfiguration("record_video")),
            parameters=[{
                "image_topic": "/skyforge/camera/image_raw",
                "output_path": LaunchConfiguration("video_path"),
                "fps": 20.0,
                "use_sim_time": True,
            }],
        ),
    ])
