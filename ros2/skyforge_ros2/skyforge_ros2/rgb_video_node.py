"""Record a live ROS 2 RGB image topic to MP4."""

from __future__ import annotations

from pathlib import Path

import numpy as np


class SkyForgeRGBVideoNode:
    """Minimal recorder for Gazebo or real-camera sensor_msgs/Image streams."""

    def __new__(cls):
        try:
            from cv_bridge import CvBridge
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Image
            from std_msgs.msg import String
        except ImportError as exc:  # pragma: no cover - requires ROS 2 runtime
            raise RuntimeError("RGB video recording requires ROS 2 cv_bridge and OpenCV") from exc
        try:
            import cv2
        except ImportError as exc:  # pragma: no cover - optional runtime dependency
            raise RuntimeError("RGB video recording requires opencv-python") from exc

        class _Node(Node):
            def __init__(self):
                super().__init__("skyforge_rgb_video_recorder")
                self.declare_parameter("image_topic", "/skyforge/camera/image_raw")
                self.declare_parameter("output_path", "outputs/skyforge_camera.mp4")
                self.declare_parameter("fps", 20.0)
                self.output_path = Path(self.get_parameter("output_path").value)
                self.output_path.parent.mkdir(parents=True, exist_ok=True)
                self.fps = float(self.get_parameter("fps").value)
                self.bridge = CvBridge()
                self.writer = None
                self.frame_count = 0
                self.cv2 = cv2
                self.status_pub = self.create_publisher(String, "/skyforge/video/status", 10)
                self.subscription = self.create_subscription(
                    Image,
                    self.get_parameter("image_topic").value,
                    self.on_image,
                    qos_profile_sensor_data,
                )
                self.get_logger().info(f"RGB video recorder waiting for {self.output_path}")

            def on_image(self, message):
                try:
                    rgb = np.asarray(self.bridge.imgmsg_to_cv2(message, desired_encoding="rgb8"))
                except Exception as exc:
                    self.get_logger().warning(f"Could not decode RGB frame: {exc}")
                    return
                if self.writer is None:
                    height, width = rgb.shape[:2]
                    fourcc = self.cv2.VideoWriter_fourcc(*"mp4v")
                    self.writer = self.cv2.VideoWriter(
                        str(self.output_path), fourcc, self.fps, (width, height)
                    )
                    if not self.writer.isOpened():
                        raise RuntimeError(f"Could not open video writer: {self.output_path}")
                self.writer.write(self.cv2.cvtColor(rgb, self.cv2.COLOR_RGB2BGR))
                self.frame_count += 1
                if self.frame_count == 1 or self.frame_count % 20 == 0:
                    status = String()
                    status.data = f"frames={self.frame_count} path={self.output_path}"
                    self.status_pub.publish(status)
                    self.get_logger().info(status.data)

            def close(self):
                if self.writer is not None:
                    self.writer.release()
                    self.writer = None

        return _Node()


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = SkyForgeRGBVideoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()
