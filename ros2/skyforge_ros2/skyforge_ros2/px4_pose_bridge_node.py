"""Convert PX4 VehicleOdometry (NED/FRD) into SkyForge ENU/FLU PoseStamped."""

from __future__ import annotations

import math


def _quat_to_matrix(w: float, x: float, y: float, z: float) -> list[list[float]]:
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def _matrix_to_quat(matrix: list[list[float]]) -> tuple[float, float, float, float]:
    trace = matrix[0][0] + matrix[1][1] + matrix[2][2]
    if trace > 0:
        scale = math.sqrt(trace + 1.0) * 2
        w = 0.25 * scale
        x = (matrix[2][1] - matrix[1][2]) / scale
        y = (matrix[0][2] - matrix[2][0]) / scale
        z = (matrix[1][0] - matrix[0][1]) / scale
    elif matrix[0][0] > matrix[1][1] and matrix[0][0] > matrix[2][2]:
        scale = math.sqrt(1.0 + matrix[0][0] - matrix[1][1] - matrix[2][2]) * 2
        w = (matrix[2][1] - matrix[1][2]) / scale
        x = 0.25 * scale
        y = (matrix[0][1] + matrix[1][0]) / scale
        z = (matrix[0][2] + matrix[2][0]) / scale
    elif matrix[1][1] > matrix[2][2]:
        scale = math.sqrt(1.0 + matrix[1][1] - matrix[0][0] - matrix[2][2]) * 2
        w = (matrix[0][2] - matrix[2][0]) / scale
        x = (matrix[0][1] + matrix[1][0]) / scale
        y = 0.25 * scale
        z = (matrix[1][2] + matrix[2][1]) / scale
    else:
        scale = math.sqrt(1.0 + matrix[2][2] - matrix[0][0] - matrix[1][1]) * 2
        w = (matrix[1][0] - matrix[0][1]) / scale
        x = (matrix[0][2] + matrix[2][0]) / scale
        y = (matrix[1][2] + matrix[2][1]) / scale
        z = 0.25 * scale
    return x, y, z, w


class SkyForgePX4PoseBridge:
    def __new__(cls):
        try:
            from geometry_msgs.msg import PoseStamped
            from px4_msgs.msg import VehicleOdometry
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
        except ImportError as exc:  # pragma: no cover - requires PX4 ROS2 workspace
            raise RuntimeError("PX4 bridge requires px4_msgs, geometry_msgs and rclpy") from exc

        class _Node(Node):
            def __init__(self):
                super().__init__("skyforge_px4_pose_bridge")
                self.declare_parameter("source_topic", "/fmu/out/vehicle_odometry")
                self.declare_parameter("target_topic", "/skyforge/uav/pose")
                self.declare_parameter("frame_id", "world")
                source = self.get_parameter("source_topic").value
                target = self.get_parameter("target_topic").value
                self.frame_id = self.get_parameter("frame_id").value
                self.publisher = self.create_publisher(PoseStamped, target, 10)
                self.subscription = self.create_subscription(
                    VehicleOdometry, source, self.on_odometry, qos_profile_sensor_data
                )
                self.get_logger().info(f"Bridging PX4 {source} -> {target} (NED/FRD to ENU/FLU)")

            def on_odometry(self, message):
                pose = PoseStamped()
                pose.header.stamp = self.get_clock().now().to_msg()
                pose.header.frame_id = self.frame_id
                pose.pose.position.x = float(message.position[1])
                pose.pose.position.y = float(message.position[0])
                pose.pose.position.z = float(-message.position[2])
                q = message.q
                ned_from_frd = _quat_to_matrix(float(q[0]), float(q[1]), float(q[2]), float(q[3]))
                ned_to_enu = [[0, 1, 0], [1, 0, 0], [0, 0, -1]]
                frd_from_flu = [[1, 0, 0], [0, -1, 0], [0, 0, -1]]
                enu_from_flu = [
                    [sum(ned_to_enu[i][k] * ned_from_frd[k][j] for k in range(3)) for j in range(3)]
                    for i in range(3)
                ]
                enu_from_flu = [
                    [sum(enu_from_flu[i][k] * frd_from_flu[k][j] for k in range(3)) for j in range(3)]
                    for i in range(3)
                ]
                qx, qy, qz, qw = _matrix_to_quat(enu_from_flu)
                pose.pose.orientation.x = qx
                pose.pose.orientation.y = qy
                pose.pose.orientation.z = qz
                pose.pose.orientation.w = qw
                self.publisher.publish(pose)

        return _Node()


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = SkyForgePX4PoseBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
