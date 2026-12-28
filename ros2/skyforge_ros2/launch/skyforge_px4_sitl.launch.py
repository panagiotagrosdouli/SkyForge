from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    camera_bridge = PythonExpression([
        "'",
        LaunchConfiguration("camera_ros_topic"),
        "@sensor_msgs/msg/Image[",
        LaunchConfiguration("camera_gz_topic"),
        "'",
    ])
    return LaunchDescription([
        DeclareLaunchArgument("method", default_value="orbit"),
        DeclareLaunchArgument("publish_rate", default_value="20.0"),
        DeclareLaunchArgument(
            "camera_gz_topic",
            default_value=(
                "/world/default/model/x500_depth_0/link/camera_link/"
                "sensor/IMX214/image"
            ),
        ),
        DeclareLaunchArgument("camera_ros_topic", default_value="/skyforge/camera/image_raw"),
        Node(
            package="skyforge_ros2",
            executable="skyforge_px4_offboard",
            name="skyforge_px4_offboard",
            output="screen",
            parameters=[{
                "method": LaunchConfiguration("method"),
                "publish_rate": LaunchConfiguration("publish_rate"),
                "use_sim_time": True,
            }],
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="skyforge_px4_camera_bridge",
            output="screen",
            parameters=[{"use_sim_time": True}],
            arguments=[
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                camera_bridge,
            ],
        ),
    ])
