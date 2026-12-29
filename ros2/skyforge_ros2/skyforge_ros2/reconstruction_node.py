"""Online RGB-frame reconstruction node for the ROS2/Gazebo pipeline."""

from __future__ import annotations

import math
import os
import sys
from pathlib import Path as FilesystemPath

import numpy as np

_skyforge_source = os.environ.get("SKYFORGE_SOURCE")
if _skyforge_source and _skyforge_source not in sys.path:
    sys.path.insert(0, _skyforge_source)

from skyforge.config import ExperimentConfig, Pose, Vec3  # noqa: E402
from skyforge.camera import CameraModel  # noqa: E402
from skyforge.reconstruction import reconstruct_proxy, write_ply  # noqa: E402
from skyforge.sfm import reconstruct_sfm  # noqa: E402


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class SkyForgeReconstructionNode:
    """Subscribe to ROS2 RGB frames and poses and periodically write a colored PLY cloud."""

    def __new__(cls):
        try:
            from geometry_msgs.msg import PoseStamped
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Image
            from sensor_msgs.msg import CameraInfo
            from std_msgs.msg import String
            from tf2_msgs.msg import TFMessage
            from cv_bridge import CvBridge
        except ImportError as exc:  # pragma: no cover - requires ROS 2 installation
            raise RuntimeError("ROS 2 reconstruction requires a sourced ROS 2 installation") from exc

        class _Node(Node):
            def __init__(self):
                super().__init__("skyforge_online_reconstruction")
                self.declare_parameter("frame_dir", "outputs/ros2_frames")
                self.declare_parameter("ply_path", "outputs/ros2_reconstruction.ply")
                self.declare_parameter("every_n_frames", 12)
                self.declare_parameter("reconstruction_mode", "proxy")
                self.declare_parameter("image_topic", "/skyforge/camera/image_raw")
                self.declare_parameter("camera_info_topic", "/skyforge/camera/camera_info")
                self.frame_dir = FilesystemPath(self.get_parameter("frame_dir").value)
                self.ply_path = FilesystemPath(self.get_parameter("ply_path").value)
                self.every_n_frames = max(int(self.get_parameter("every_n_frames").value), 2)
                self.reconstruction_mode = self.get_parameter("reconstruction_mode").value
                self.image_topic = self.get_parameter("image_topic").value
                self.camera_info_topic = self.get_parameter("camera_info_topic").value
                self.frame_dir.mkdir(parents=True, exist_ok=True)
                self.frames: list[np.ndarray] = []
                self.poses: list[Pose] = []
                self.last_pose: Pose | None = None
                self.gazebo_pose: Pose | None = None
                self.gazebo_pose_logged = False
                self.camera_model: CameraModel | None = None
                self.frame_index = 0
                self.fallback_config = ExperimentConfig()
                self.fallback_pose_warned = False
                self.bridge = CvBridge()
                self.image_sub = self.create_subscription(
                    Image, self.image_topic, self.on_image, qos_profile_sensor_data
                )
                self.pose_sub = self.create_subscription(
                    PoseStamped, "/skyforge/uav/pose", self.on_pose, 10
                )
                self.gazebo_pose_sub = self.create_subscription(
                    TFMessage, "/skyforge/gazebo/poses", self.on_gazebo_pose, 10
                )
                self.camera_info_sub = self.create_subscription(
                    CameraInfo, self.camera_info_topic, self.on_camera_info, qos_profile_sensor_data
                )
                self.status_pub = self.create_publisher(
                    String, "/skyforge/reconstruction/status", 10
                )
                self.get_logger().info("SkyForge online reconstruction started")

            def on_camera_info(self, message):
                if len(message.k) >= 9 and message.k[0] > 0 and message.k[4] > 0:
                    self.camera_model = CameraModel(
                        width=message.width,
                        height=message.height,
                        fx=message.k[0],
                        fy=message.k[4],
                        cx=message.k[2],
                        cy=message.k[5],
                    )

            def on_pose(self, message):
                orientation = message.pose.orientation
                self.last_pose = Pose(
                    Vec3(
                        message.pose.position.x,
                        message.pose.position.y,
                        message.pose.position.z,
                    ),
                    yaw=_yaw_from_quaternion(
                        orientation.x, orientation.y, orientation.z, orientation.w
                    ),
                )

            def on_gazebo_pose(self, message):
                for transform in message.transforms:
                    frame = (
                        f"{transform.header.frame_id}/{transform.child_frame_id}"
                    ).lower()
                    child = transform.child_frame_id.lower()
                    if "x500" not in frame and "base_link" not in child:
                        continue
                    translation = transform.transform.translation
                    orientation = transform.transform.rotation
                    self.gazebo_pose = Pose(
                        Vec3(translation.x, translation.y, translation.z),
                        yaw=_yaw_from_quaternion(
                            orientation.x,
                            orientation.y,
                            orientation.z,
                            orientation.w,
                        ),
                    )
                    if not self.gazebo_pose_logged:
                        self.get_logger().info(
                            "Gazebo pose telemetry active; using measured simulator pose"
                        )
                        self.gazebo_pose_logged = True
                    return

            def planned_proxy_pose(self):
                if self.reconstruction_mode != "proxy":
                    return None
                if not self.fallback_pose_warned:
                    self.get_logger().warning(
                        "No PX4 local pose received; proxy reconstruction uses planned orbit poses. "
                        "RGB frames remain real, but SfM mode still requires measured pose/CameraInfo."
                    )
                    self.fallback_pose_warned = True
                cfg = self.fallback_config
                angle = 2.0 * math.pi * (self.frame_index % cfg.orbit_views) / cfg.orbit_views
                return Pose(
                    Vec3(
                        cfg.structure_center.x + cfg.orbit_radius * math.cos(angle),
                        cfg.structure_center.y + cfg.orbit_radius * math.sin(angle),
                        cfg.orbit_altitude,
                    ),
                    yaw=angle + math.pi,
                )

            def on_image(self, message):
                pose = self.last_pose or self.gazebo_pose or self.planned_proxy_pose()
                if pose is None:
                    return
                try:
                    image = self.bridge.imgmsg_to_cv2(message, desired_encoding="rgb8")
                except Exception as exc:
                    self.get_logger().warning(f"Could not decode camera frame: {exc}")
                    return
                image = np.asarray(image).copy()
                np.save(self.frame_dir / f"frame_{self.frame_index:05d}.npy", image)
                self.frame_index += 1

                # Keep only the reconstruction samples in RAM. The previous
                # implementation retained every full-resolution RGB frame and
                # could exhaust memory during a long PX4/Gazebo run.
                if self.frame_index % self.every_n_frames != 0:
                    return
                self.frames.append(image)
                self.poses.append(pose)

                if self.reconstruction_mode == "sfm":
                    if self.camera_model is None:
                        self.get_logger().warning("Waiting for calibrated CameraInfo before RGB SfM")
                        return
                    try:
                        cloud = reconstruct_sfm(self.frames, self.camera_model)
                    except RuntimeError as exc:
                        self.get_logger().error(str(exc))
                        return
                else:
                    cloud = reconstruct_proxy(self.frames, self.poses)
                write_ply(cloud, self.ply_path)
                status = String()
                status.data = f"frames={len(self.frames)} points={len(cloud)} path={self.ply_path}"
                self.status_pub.publish(status)
                self.get_logger().info(status.data)

        return _Node()


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = SkyForgeReconstructionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
