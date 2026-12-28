from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("method", default_value="orbit"),
        DeclareLaunchArgument("speed", default_value="2.0"),
        DeclareLaunchArgument("avoid_obstacles", default_value="false"),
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
            }],
        ),
    ])
