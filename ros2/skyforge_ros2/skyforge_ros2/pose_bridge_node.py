"""Bridge a flight-controller PoseStamped topic into the SkyForge pose contract."""

from __future__ import annotations


class SkyForgePoseBridge:
    """Republish MAVROS or another geometry_msgs/PoseStamped source topic."""

    def __new__(cls):
        try:
            from geometry_msgs.msg import PoseStamped
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
        except ImportError as exc:  # pragma: no cover - requires ROS 2 installation
            raise RuntimeError("ROS 2 pose bridge requires geometry_msgs and rclpy") from exc

        class _Node(Node):
            def __init__(self):
                super().__init__("skyforge_pose_bridge")
                self.declare_parameter("source_topic", "/mavros/local_position/pose")
                self.declare_parameter("target_topic", "/skyforge/uav/pose")
                self.declare_parameter("frame_id", "world")
                source = self.get_parameter("source_topic").value
                target = self.get_parameter("target_topic").value
                self.frame_id = self.get_parameter("frame_id").value
                self.publisher = self.create_publisher(PoseStamped, target, 10)
                self.subscription = self.create_subscription(
                    PoseStamped, source, self.on_pose, qos_profile_sensor_data
                )
                self.get_logger().info(f"Bridging {source} -> {target}")

            def on_pose(self, message):
                message.header.frame_id = self.frame_id
                self.publisher.publish(message)

        return _Node()


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = SkyForgePoseBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
