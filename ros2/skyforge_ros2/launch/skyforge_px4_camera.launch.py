from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    package_share = get_package_share_directory("skyforge_ros2")
    camera_launch = PathJoinSubstitution([package_share, "launch", "skyforge_real_camera.launch.py"])
    return LaunchDescription([
        DeclareLaunchArgument("device", default_value="/dev/video0"),
        DeclareLaunchArgument("camera_info_url", default_value=""),
        DeclareLaunchArgument("px4_pose_topic", default_value="/fmu/out/vehicle_odometry"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(camera_launch),
            launch_arguments={
                "device": LaunchConfiguration("device"),
                "camera_info_url": LaunchConfiguration("camera_info_url"),
                "use_sim_pose": "false",
            }.items(),
        ),
        Node(
            package="skyforge_ros2",
            executable="skyforge_px4_pose_bridge",
            name="skyforge_px4_pose_bridge",
            output="screen",
            parameters=[{
                "source_topic": LaunchConfiguration("px4_pose_topic"),
                "target_topic": "/skyforge/uav/pose",
                "frame_id": "world",
            }],
        ),
    ])
