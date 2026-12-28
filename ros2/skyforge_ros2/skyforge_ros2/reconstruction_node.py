"""Online RGB-frame reconstruction node for the ROS2/Gazebo pipeline."""

from __future__ import annotations

import math
from pathlib import Path as FilesystemPath

import numpy as np

from skyforge.config import Pose, Vec3
from skyforge.reconstruction import reconstruct_proxy, write_ply


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class SkyForgeReconstructionNode:
    """Subscribe to ROS2 RGB frames and poses and periodically write a colored PLY cloud."""

    def __new__(cls):
        try:
            from geometry_msgs.msg import PoseStamped
            from rclpy.node import Node
            from sensor_msgs.msg import Image
            from std_msgs.msg import String
        except ImportError as exc:  # pragma: no cover - requires ROS 2 installation
            raise RuntimeError("ROS 2 reconstruction requires a sourced ROS 2 installation") from exc

        class _Node(Node):
            def __init__(self):
                super().__init__("skyforge_online_reconstruction")
                self.declare_parameter("frame_dir", "outputs/ros2_frames")
                self.declare_parameter("ply_path", "outputs/ros2_reconstruction.ply")
                self.declare_parameter("every_n_frames", 12)
                self.frame_dir = FilesystemPath(self.get_parameter("frame_dir").value)
                self.ply_path = FilesystemPath(self.get_parameter("ply_path").value)
                self.every_n_frames = max(int(self.get_parameter("every_n_frames").value), 2)
                self.frame_dir.mkdir(parents=True, exist_ok=True)
                self.frames: list[np.ndarray] = []
                self.poses: list[Pose] = []
                self.last_pose: Pose | None = None
                self.frame_index = 0
                self.image_sub = self.create_subscription(
                    Image, "/skyforge/camera/image_raw", self.on_image, 10
                )
                self.pose_sub = self.create_subscription(
                    PoseStamped, "/skyforge/uav/pose", self.on_pose, 10
                )
                self.status_pub = self.create_publisher(
                    String, "/skyforge/reconstruction/status", 10
                )
                self.get_logger().info("SkyForge online reconstruction started")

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

            def on_image(self, message):
                if self.last_pose is None or message.encoding not in {"rgb8", "bgr8"}:
                    return
                channels = 3
                row_width = message.step // channels
                image = np.frombuffer(message.data, dtype=np.uint8).reshape(
                    (message.height, row_width, channels)
                )[:, : message.width, :]
                if message.encoding == "bgr8":
                    image = image[:, :, ::-1]
                image = image.copy()
                self.frames.append(image)
                self.poses.append(self.last_pose)
                np.save(self.frame_dir / f"frame_{self.frame_index:05d}.npy", image)
                self.frame_index += 1
                if len(self.frames) >= self.every_n_frames and len(self.frames) % self.every_n_frames == 0:
                    cloud = reconstruct_proxy(self.frames, self.poses)
                    write_ply(cloud, self.ply_path)
                    status = String()
                    status.data = f"frames={len(self.frames)} points={len(cloud)} path={self.ply_path}"
                    self.status_pub.publish(status)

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
