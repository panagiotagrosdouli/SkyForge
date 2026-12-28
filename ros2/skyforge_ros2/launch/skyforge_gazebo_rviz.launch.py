from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("skyforge_ros2")
    gazebo_launch = PathJoinSubstitution([
        package_share, "launch", "skyforge_gazebo.launch.py"
    ])
    rviz_config = PathJoinSubstitution([package_share, "rviz", "skyforge.rviz"])
    return LaunchDescription([
        DeclareLaunchArgument("method", default_value="orbit"),
        DeclareLaunchArgument("speed", default_value="2.0"),
        DeclareLaunchArgument("reconstruction_mode", default_value="proxy"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={
                "method": LaunchConfiguration("method"),
                "speed": LaunchConfiguration("speed"),
                "reconstruction_mode": LaunchConfiguration("reconstruction_mode"),
                "headless": LaunchConfiguration("headless"),
            }.items(),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="skyforge_rviz",
            output="screen",
            condition=IfCondition(LaunchConfiguration("rviz")),
            arguments=["-d", rviz_config],
            parameters=[{"use_sim_time": True}],
        ),
    ])
