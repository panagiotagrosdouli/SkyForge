"""ROS 2 node that streams the SkyForge kinematic flight into RViz-compatible topics."""

from __future__ import annotations

import math
import os
import sys
from pathlib import Path as FilesystemPath

import numpy as np

_skyforge_source = os.environ.get("SKYFORGE_SOURCE")
if _skyforge_source and _skyforge_source not in sys.path:
    sys.path.insert(0, _skyforge_source)

from skyforge.config import ExperimentConfig  # noqa: E402
from skyforge.flight import KinematicUAVSimulator, SphereObstacle  # noqa: E402
from skyforge.planning import avoid_spherical_obstacles, plan_lawnmower, plan_orbit  # noqa: E402


def _quaternion_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class SkyForgeSimulationNode:
    """ROS 2 implementation is imported lazily so the main package stays ROS-free."""

    def __new__(cls):
        try:
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from geometry_msgs.msg import PoseStamped
            from nav_msgs.msg import Path
            from std_msgs.msg import String
            from sensor_msgs.msg import Image
            from visualization_msgs.msg import Marker
            from std_srvs.srv import Trigger
            from cv_bridge import CvBridge
            from ros_gz_interfaces.srv import SetEntityPose
        except ImportError as exc:  # pragma: no cover - requires ROS 2 installation
            raise RuntimeError(
                "ROS 2 integration requires a sourced ROS 2 installation and rosdep dependencies"
            ) from exc

        class _Node(Node):
            def __init__(self):
                super().__init__("skyforge_simulation")
                self.declare_parameter("method", "orbit")
                self.declare_parameter("speed", 2.0)
                self.declare_parameter("publish_rate", 20.0)
                self.declare_parameter("capture_dir", "outputs/ros2_frames")
                self.declare_parameter("autostart", True)
                self.declare_parameter("gazebo_control", False)
                self.declare_parameter("gazebo_service", "/world/skyforge_world/set_pose")
                self.declare_parameter("gazebo_entity_name", "skyforge_uav")
                self.declare_parameter("camera_look_at_target", False)
                self.declare_parameter("avoid_obstacles", False)
                config = ExperimentConfig()
                method = self.get_parameter("method").get_parameter_value().string_value
                speed = self.get_parameter("speed").get_parameter_value().double_value
                if method == "lawnmower":
                    waypoints = plan_lawnmower(
                        config.scene_size, config.lawnmower_altitude, config.lawnmower_spacing
                    )
                else:
                    waypoints = plan_orbit(
                        config.structure_center,
                        config.orbit_radius,
                        config.orbit_altitude,
                        config.orbit_views,
                    )
                obstacles = [SphereObstacle(config.structure_center, config.structure_radius)]
                if bool(self.get_parameter("avoid_obstacles").value):
                    waypoints = avoid_spherical_obstacles(waypoints, obstacles)
                self.states = KinematicUAVSimulator(
                    max_speed=speed,
                    obstacles=obstacles,
                ).run(waypoints).states
                self.index = 0
                self.running = bool(self.get_parameter("autostart").value)
                self.gazebo_control = bool(self.get_parameter("gazebo_control").value)
                self.gazebo_entity_name = self.get_parameter("gazebo_entity_name").value
                self.camera_look_at_target = bool(self.get_parameter("camera_look_at_target").value)
                self.target_center = config.structure_center
                self.gazebo_request_pending = False
                self.path = Path()
                self.pose_pub = self.create_publisher(PoseStamped, "/skyforge/uav/pose", 10)
                self.path_pub = self.create_publisher(Path, "/skyforge/uav/path", 10)
                self.status_pub = self.create_publisher(String, "/skyforge/uav/status", 10)
                self.marker_pub = self.create_publisher(Marker, "/skyforge/structure", 10)
                self.capture_dir = FilesystemPath(self.get_parameter("capture_dir").value)
                self.capture_dir.mkdir(parents=True, exist_ok=True)
                self.image_index = 0
                self.bridge = CvBridge()
                self.image_sub = self.create_subscription(
                    Image, "/skyforge/camera/image_raw", self.on_image, qos_profile_sensor_data
                )
                self.start_srv = self.create_service(Trigger, "/skyforge/mission/start", self.start_mission)
                self.stop_srv = self.create_service(Trigger, "/skyforge/mission/stop", self.stop_mission)
                self.reset_srv = self.create_service(Trigger, "/skyforge/mission/reset", self.reset_mission)
                self.gazebo_client = None
                if self.gazebo_control:
                    service_name = self.get_parameter("gazebo_service").value
                    self.gazebo_client = self.create_client(SetEntityPose, service_name)
                    self.get_logger().info(f"Gazebo pose control enabled: {service_name}")
                period = 1.0 / max(self.get_parameter("publish_rate").value, 1.0)
                self.timer = self.create_timer(period, self.tick)
                self.get_logger().info(f"SkyForge ROS2 simulation started: {method}")

            def start_mission(self, request, response):
                del request
                self.running = True
                response.success = True
                response.message = "mission started"
                return response

            def stop_mission(self, request, response):
                del request
                self.running = False
                response.success = True
                response.message = "mission stopped"
                return response

            def reset_mission(self, request, response):
                del request
                self.index = 0
                self.path.poses.clear()
                self.running = False
                response.success = True
                response.message = "mission reset"
                return response

            def on_image(self, message):
                try:
                    image = self.bridge.imgmsg_to_cv2(message, desired_encoding="rgb8")
                except Exception as exc:
                    self.get_logger().warning(f"Could not decode camera frame: {exc}")
                    return
                image = np.asarray(image)
                np.save(self.capture_dir / f"frame_{self.image_index:05d}.npy", image)
                self.image_index += 1

            def _header(self, message):
                message.header.stamp = self.get_clock().now().to_msg()
                message.header.frame_id = "world"
                return message

            def _set_gazebo_pose(self, state):
                if self.gazebo_client is None or self.gazebo_request_pending:
                    return
                if not self.gazebo_client.service_is_ready():
                    return
                request = SetEntityPose.Request()
                request.entity.name = self.gazebo_entity_name
                request.entity.type = 2
                request.pose.position.x = state.pose.position.x
                request.pose.position.y = state.pose.position.y
                request.pose.position.z = state.pose.position.z
                qx, qy, qz, qw = _quaternion_from_yaw(self._command_yaw(state))
                request.pose.orientation.x = qx
                request.pose.orientation.y = qy
                request.pose.orientation.z = qz
                request.pose.orientation.w = qw
                self.gazebo_request_pending = True
                future = self.gazebo_client.call_async(request)
                future.add_done_callback(lambda _: setattr(self, "gazebo_request_pending", False))

            def _command_yaw(self, state):
                if not self.camera_look_at_target:
                    return state.pose.yaw
                return math.atan2(
                    self.target_center.y - state.pose.position.y,
                    self.target_center.x - state.pose.position.x,
                )

            def tick(self):
                if not self.states:
                    return
                state = self.states[min(self.index, len(self.states) - 1)]
                pose = PoseStamped()
                self._header(pose)
                pose.pose.position.x = state.pose.position.x
                pose.pose.position.y = state.pose.position.y
                pose.pose.position.z = state.pose.position.z
                qx, qy, qz, qw = _quaternion_from_yaw(self._command_yaw(state))
                pose.pose.orientation.x = qx
                pose.pose.orientation.y = qy
                pose.pose.orientation.z = qz
                pose.pose.orientation.w = qw
                self.pose_pub.publish(pose)
                self._set_gazebo_pose(state)
                self.path.header = pose.header
                self.path.poses.append(pose)
                self.path_pub.publish(self.path)
                status = String()
                status.data = (
                    f"running={self.running} step={state.step} time={state.time:.2f} "
                    f"waypoint={state.target_index} collision={state.collision} "
                    f"reached={state.reached_target}"
                )
                self.status_pub.publish(status)
                marker = Marker()
                self._header(marker)
                marker.ns = "skyforge"
                marker.id = 1
                marker.type = Marker.SPHERE
                marker.action = Marker.ADD
                marker.pose.position.x = 0.0
                marker.pose.position.y = 0.0
                marker.pose.position.z = 3.0
                marker.scale.x = marker.scale.y = marker.scale.z = 5.0
                marker.color.r = 0.9
                marker.color.g = 0.25
                marker.color.b = 0.15
                marker.color.a = 0.45
                self.marker_pub.publish(marker)
                if self.running and self.index < len(self.states) - 1:
                    self.index += 1
                elif self.index >= len(self.states) - 1:
                    self.running = False

        return _Node()


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = SkyForgeSimulationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
