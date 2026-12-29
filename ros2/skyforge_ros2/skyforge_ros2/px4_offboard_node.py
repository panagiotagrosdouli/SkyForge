"""PX4 ROS 2 offboard controller for the real SITL/Gazebo profile."""

from __future__ import annotations

import math
import os
import sys

_skyforge_source = os.environ.get("SKYFORGE_SOURCE")
if _skyforge_source and _skyforge_source not in sys.path:
    sys.path.insert(0, _skyforge_source)

from skyforge.config import ExperimentConfig  # noqa: E402
from skyforge.planning import plan_lawnmower, plan_orbit  # noqa: E402


def _enu_to_ned(x: float, y: float, z: float) -> tuple[float, float, float]:
    return y, x, -z


def _enu_yaw_to_ned(yaw: float) -> float:
    return math.atan2(math.cos(yaw), math.sin(yaw))


class SkyForgePX4OffboardNode:
    """Publish the planned SkyForge survey as PX4 offboard setpoints."""

    def __new__(cls):
        try:
            from geometry_msgs.msg import PoseStamped
            from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand
            from px4_msgs.msg import VehicleLocalPosition, VehicleOdometry, VehicleStatus
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from std_msgs.msg import String
        except ImportError as exc:  # pragma: no cover - requires PX4 ROS2 workspace
            raise RuntimeError(
                "PX4 profile requires px4_msgs and a sourced uXRCE-DDS ROS2 workspace"
            ) from exc

        class _Node(Node):
            def __init__(self):
                super().__init__("skyforge_px4_offboard")
                self.declare_parameter("method", "orbit")
                self.declare_parameter("publish_rate", 20.0)
                self.declare_parameter("setpoint_delay", 10)
                config = ExperimentConfig()
                method = self.get_parameter("method").value
                if method == "lawnmower":
                    self.waypoints = plan_lawnmower(
                        config.scene_size,
                        config.lawnmower_altitude,
                        config.lawnmower_spacing,
                        config.structure_center.z,
                    )
                else:
                    self.waypoints = plan_orbit(
                        config.structure_center,
                        config.orbit_radius,
                        config.orbit_altitude,
                        config.orbit_views,
                    )
                self.index = 0
                self.counter = 0
                self.local_position = None
                self.vehicle_odometry = None
                self.vehicle_status = None
                self.position_pub = self.create_publisher(
                    TrajectorySetpoint, "/fmu/in/trajectory_setpoint", 10
                )
                self.offboard_pub = self.create_publisher(
                    OffboardControlMode, "/fmu/in/offboard_control_mode", 10
                )
                self.command_pub = self.create_publisher(
                    VehicleCommand, "/fmu/in/vehicle_command", 10
                )
                self.pose_pub = self.create_publisher(PoseStamped, "/skyforge/uav/pose", 10)
                self.status_pub = self.create_publisher(String, "/skyforge/uav/status", 10)
                self.create_subscription(
                    VehicleLocalPosition,
                    "/fmu/out/vehicle_local_position",
                    self.on_local_position,
                    qos_profile_sensor_data,
                )
                self.create_subscription(
                    VehicleOdometry,
                    "/fmu/out/vehicle_odometry",
                    self.on_vehicle_odometry,
                    qos_profile_sensor_data,
                )
                self.create_subscription(
                    VehicleStatus,
                    "/fmu/out/vehicle_status",
                    self.on_vehicle_status,
                    qos_profile_sensor_data,
                )
                period = 1.0 / max(float(self.get_parameter("publish_rate").value), 2.0)
                self.timer = self.create_timer(period, self.tick)
                self.get_logger().info(
                    f"PX4 offboard controller started: {method}, {len(self.waypoints)} waypoints"
                )

            def timestamp(self):
                return int(self.get_clock().now().nanoseconds / 1000)

            def on_local_position(self, message):
                self.local_position = message

            def on_vehicle_odometry(self, message):
                self.vehicle_odometry = message

            def on_vehicle_status(self, message):
                self.vehicle_status = message

            def current_position_ned(self):
                if self.local_position is not None:
                    return (
                        self.local_position.x,
                        self.local_position.y,
                        self.local_position.z,
                        "vehicle_local_position",
                    )
                if self.vehicle_odometry is not None and len(self.vehicle_odometry.position) >= 3:
                    return (
                        self.vehicle_odometry.position[0],
                        self.vehicle_odometry.position[1],
                        self.vehicle_odometry.position[2],
                        "vehicle_odometry",
                    )
                return None

            def publish_offboard_mode(self):
                message = OffboardControlMode()
                message.timestamp = self.timestamp()
                message.position = True
                message.velocity = False
                message.acceleration = False
                message.attitude = False
                message.body_rate = False
                self.offboard_pub.publish(message)

            def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
                message = VehicleCommand()
                message.timestamp = self.timestamp()
                message.param1 = float(param1)
                message.param2 = float(param2)
                message.command = command
                message.target_system = 1
                message.target_component = 1
                message.source_system = 1
                message.source_component = 1
                message.from_external = True
                self.command_pub.publish(message)

            def publish_setpoint(self):
                waypoint = self.waypoints[min(self.index, len(self.waypoints) - 1)]
                north, east, down = _enu_to_ned(*waypoint.position.as_tuple())
                message = TrajectorySetpoint()
                message.timestamp = self.timestamp()
                message.position = [north, east, down]
                message.velocity = [float("nan")] * 3
                message.acceleration = [float("nan")] * 3
                message.jerk = [float("nan")] * 3
                message.yaw = _enu_yaw_to_ned(waypoint.yaw)
                message.yawspeed = float("nan")
                self.position_pub.publish(message)

            def publish_ros_pose(self):
                current = self.current_position_ned()
                if current is None:
                    return
                north, east, down, source = current
                message = PoseStamped()
                message.header.stamp = self.get_clock().now().to_msg()
                message.header.frame_id = "world"
                message.pose.position.x = east
                message.pose.position.y = north
                message.pose.position.z = -down
                if source == "vehicle_odometry" and len(self.vehicle_odometry.q) >= 4:
                    qw, qx, qy, qz = self.vehicle_odometry.q[:4]
                    yaw_ned = math.atan2(
                        2.0 * (qw * qz + qx * qy),
                        1.0 - 2.0 * (qy * qy + qz * qz),
                    )
                    message.pose.orientation.w = 1.0
                    message.pose.orientation.z = math.sin(
                        _enu_yaw_to_ned(yaw_ned) / 2.0
                    )
                    message.pose.orientation.w = math.cos(
                        _enu_yaw_to_ned(yaw_ned) / 2.0
                    )
                else:
                    message.pose.orientation.w = 1.0
                self.pose_pub.publish(message)

            def tick(self):
                self.publish_offboard_mode()
                self.publish_setpoint()
                self.publish_ros_pose()
                self.counter += 1
                delay = int(self.get_parameter("setpoint_delay").value)
                if self.counter == delay:
                    self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                    self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                current = self.current_position_ned()
                if self.counter > delay and current is not None:
                    north_current, east_current, down_current, source = current
                    waypoint = self.waypoints[min(self.index, len(self.waypoints) - 1)]
                    north, east, down = _enu_to_ned(*waypoint.position.as_tuple())
                    error = math.sqrt(
                        (north_current - north) ** 2
                        + (east_current - east) ** 2
                        + (down_current - down) ** 2
                    )
                    if error < 0.6 and self.index < len(self.waypoints) - 1:
                        self.index += 1
                    status = String()
                    status.data = f"px4_offboard=True source={source} waypoint={self.index} error={error:.2f}m"
                    self.status_pub.publish(status)

        return _Node()


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = SkyForgePX4OffboardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
