from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    target_model = str(
        Path(get_package_share_directory("skyforge_ros2")) / "models" / "target_structure.sdf"
    )
    camera_info_bridge = PythonExpression([
        "'",
        LaunchConfiguration("camera_info_gz_topic"),
        "@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'",
    ])
    camera_info_remap = PythonExpression([
        "'",
        LaunchConfiguration("camera_info_gz_topic"),
        ":=/skyforge/camera/camera_info'",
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
        DeclareLaunchArgument(
            "camera_info_gz_topic",
            default_value=(
                "/world/default/model/x500_depth_0/link/camera_link/"
                "sensor/IMX214/camera_info"
            ),
        ),
        DeclareLaunchArgument("reconstruction_mode", default_value="proxy"),
        DeclareLaunchArgument("record_video", default_value="false"),
        DeclareLaunchArgument("video_path", default_value="outputs/px4_camera.mp4"),
        DeclareLaunchArgument("gazebo_world", default_value="default"),
        DeclareLaunchArgument(
            "gazebo_pose_gz_topic",
            default_value="/world/default/pose/info",
        ),
        DeclareLaunchArgument("spawn_target", default_value="true"),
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
            name="skyforge_px4_clock_bridge",
            output="screen",
            parameters=[{"use_sim_time": True}],
            arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        ),
        Node(
            package="ros_gz_image",
            executable="image_bridge",
            name="skyforge_px4_camera_image_bridge",
            output="screen",
            parameters=[{"use_sim_time": True}],
            arguments=[
                LaunchConfiguration("camera_gz_topic"),
            ],
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="skyforge_px4_camera_info_bridge",
            output="screen",
            parameters=[{"use_sim_time": True}],
            arguments=[camera_info_bridge, "--ros-args", "-r", camera_info_remap],
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="skyforge_px4_gazebo_pose_bridge",
            output="screen",
            parameters=[{"use_sim_time": True}],
            arguments=[
                PythonExpression([
                    "'",
                    LaunchConfiguration("gazebo_pose_gz_topic"),
                    "@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'",
                ]),
                "--ros-args",
                "-r",
                PythonExpression([
                    "'",
                    LaunchConfiguration("gazebo_pose_gz_topic"),
                    ":=/skyforge/gazebo/poses'",
                ]),
            ],
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            name="skyforge_px4_target_structure",
            output="screen",
            condition=IfCondition(LaunchConfiguration("spawn_target")),
            arguments=[
                "-world", LaunchConfiguration("gazebo_world"),
                "-file", target_model,
                "-name", "skyforge_target_structure",
                "-x", "0.0",
                "-y", "0.0",
                "-z", "0.0",
            ],
        ),
        Node(
            package="skyforge_ros2",
            executable="skyforge_reconstruction_node",
            name="skyforge_px4_reconstruction",
            output="screen",
            parameters=[{
                "frame_dir": "outputs/px4_frames",
                "ply_path": "outputs/px4_reconstruction.ply",
                "every_n_frames": 12,
                "reconstruction_mode": LaunchConfiguration("reconstruction_mode"),
                "image_topic": LaunchConfiguration("camera_gz_topic"),
                "camera_info_topic": "/skyforge/camera/camera_info",
                "use_sim_time": True,
            }],
        ),
        Node(
            package="skyforge_ros2",
            executable="skyforge_rgb_video",
            name="skyforge_px4_rgb_video_recorder",
            output="screen",
            condition=IfCondition(LaunchConfiguration("record_video")),
            parameters=[{
                "image_topic": LaunchConfiguration("camera_gz_topic"),
                "output_path": LaunchConfiguration("video_path"),
                "fps": 20.0,
                "use_sim_time": True,
            }],
        ),
    ])
