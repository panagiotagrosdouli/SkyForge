"""3D flight-video rendering for SkyForge simulations."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from .config import Pose, Vec3
from .flight import FlightResult, KinematicUAVSimulator, SphereObstacle
from .planning import plan_lawnmower, plan_orbit
from .reconstruction import reconstruct_proxy
from .simulation import SyntheticScene, SyntheticSimulator


def _sphere(center: Vec3, radius: float, resolution: int = 18) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    u = np.linspace(0, 2 * np.pi, resolution)
    v = np.linspace(0, np.pi, resolution // 2)
    x = center.x + radius * np.outer(np.cos(u), np.sin(v))
    y = center.y + radius * np.outer(np.sin(u), np.sin(v))
    z = center.z + radius * np.outer(np.ones_like(u), np.cos(v))
    return x, y, z


def create_flight_video(
    result: FlightResult,
    waypoints: list[Pose],
    structure_center: Vec3,
    structure_radius: float,
    output_path: str | Path,
    fps: int = 20,
    max_frames: int = 360,
    camera_frames: list[np.ndarray] | None = None,
) -> Path:
    """Render a 3D MP4 showing the actual simulated UAV motion and camera direction."""
    try:
        import matplotlib.pyplot as plt
        from matplotlib.animation import FFMpegWriter, FuncAnimation
    except ImportError as exc:  # pragma: no cover - optional dependency
        raise RuntimeError("video generation requires: pip install -e '.[plots]'") from exc
    if not result.states:
        raise ValueError("cannot render a video for an empty flight result")
    output = Path(output_path)
    output.parent.mkdir(parents=True, exist_ok=True)
    states = result.states
    if len(states) > max_frames:
        indices = np.linspace(0, len(states) - 1, max_frames).astype(int)
        states = [result.states[index] for index in indices]
    if camera_frames is None:
        camera_frames = [
            SyntheticSimulator(SyntheticScene(structure_center, structure_radius)).render(state.pose)
            for state in states
        ]
    elif len(camera_frames) != len(states):
        source_indices = np.linspace(0, len(camera_frames) - 1, len(states)).astype(int)
        camera_frames = [camera_frames[index] for index in source_indices]
    all_points = np.array([state.pose.position.as_tuple() for state in result.states])
    waypoint_points = np.array([pose.position.as_tuple() for pose in waypoints])
    margin = 2.0
    low = np.minimum(all_points.min(axis=0), waypoint_points.min(axis=0)) - margin
    high = np.maximum(all_points.max(axis=0), waypoint_points.max(axis=0)) + margin
    fig = plt.figure(figsize=(10, 7), facecolor="#0c1220")
    ax = fig.add_subplot(111, projection="3d", facecolor="#0c1220")
    ax.set_xlim(low[0], high[0])
    ax.set_ylim(low[1], high[1])
    ax.set_zlim(max(0.0, low[2]), high[2])
    ax.set_xlabel("X", color="white")
    ax.set_ylabel("Y", color="white")
    ax.set_zlabel("Z", color="white")
    ax.tick_params(colors="white")
    ax.set_title("SkyForge — ROS 2 / Gazebo RGB survey", color="white", pad=15)
    ax.plot(waypoint_points[:, 0], waypoint_points[:, 1], waypoint_points[:, 2],
            "--", color="#7b8794", alpha=0.55, label="planned trajectory")
    sx, sy, sz = _sphere(structure_center, structure_radius)
    ax.plot_surface(sx, sy, sz, color="#e76f51", alpha=0.35, linewidth=0)
    actual_line, = ax.plot([], [], [], color="#4cc9f0", linewidth=2.5, label="actual flight")
    uav_point, = ax.plot([], [], [], "o", color="#f9c74f", markersize=8, label="UAV")
    camera_line, = ax.plot([], [], [], color="#90be6d", linewidth=1.5, label="camera axis")
    status = ax.text2D(0.03, 0.94, "", transform=ax.transAxes, color="white", family="monospace")
    overlay = ax.text2D(
        0.03,
        0.04,
        "ROS 2 / Gazebo Sim\n"
        "bridge: ros_gz_bridge\n"
        "RGB: /skyforge/camera/image_raw\n"
        "reconstruction: online proxy PLY",
        transform=ax.transAxes,
        color="#d7e3f4",
        family="monospace",
        fontsize=8,
        bbox={"facecolor": "#111827", "edgecolor": "#334155", "alpha": 0.9},
    )
    ax.legend(loc="upper right")
    ax.view_init(elev=27, azim=-55)
    camera_ax = fig.add_axes([0.72, 0.06, 0.23, 0.23])
    camera_ax.set_title("RGB camera", color="white", fontsize=9)
    camera_ax.axis("off")
    camera_image = camera_ax.imshow(camera_frames[0])
    point_cloud = ax.scatter([], [], [], s=2, c="#d9f99d", alpha=0.35, label="online cloud")
    cloud_cache: dict[int, np.ndarray] = {}

    def update(index: int):
        current = states[index]
        flown = np.array([state.pose.position.as_tuple() for state in states[: index + 1]])
        position = np.array(current.pose.position.as_tuple())
        actual_line.set_data(flown[:, 0], flown[:, 1])
        actual_line.set_3d_properties(flown[:, 2])
        uav_point.set_data([position[0]], [position[1]])
        uav_point.set_3d_properties([position[2]])
        camera_yaw = np.arctan2(
            structure_center.y - current.pose.position.y,
            structure_center.x - current.pose.position.x,
        )
        axis = np.array([np.cos(camera_yaw), np.sin(camera_yaw), 0.0]) * 1.5
        camera_line.set_data([position[0], position[0] + axis[0]], [position[1], position[1] + axis[1]])
        camera_line.set_3d_properties([position[2], position[2] + axis[2]])
        status.set_text(
            f"t={current.time:6.1f}s  waypoint={current.target_index:02d}  "
            f"collision={current.collision}  completed={result.completed}\n"
            f"pose=({position[0]:5.1f},{position[1]:5.1f},{position[2]:4.1f})  "
            f"RGB frames={index + 1:03d}"
        )
        camera_image.set_data(camera_frames[index])
        cache_key = index // 8
        if cache_key not in cloud_cache:
            cloud_cache[cache_key] = reconstruct_proxy(
                camera_frames[: index + 1], [state.pose for state in states[: index + 1]]
            )
        cloud = cloud_cache[cache_key]
        if len(cloud) > 2500:
            cloud = cloud[np.linspace(0, len(cloud) - 1, 2500).astype(int)]
        if len(cloud):
            point_cloud._offsets3d = (cloud[:, 0], cloud[:, 1], cloud[:, 2])
            point_cloud.set_color(np.column_stack([cloud[:, 3:6], np.full(len(cloud), 0.35)]))
        return actual_line, uav_point, camera_line, status, overlay, camera_image, point_cloud

    animation = FuncAnimation(fig, update, frames=len(states), interval=1000 / fps, blit=False)
    animation.save(output, writer=FFMpegWriter(fps=fps, bitrate=1800))
    plt.close(fig)
    return output


def simulate_to_video(
    method: str,
    output_path: str | Path,
    speed: float = 2.0,
    fps: int = 20,
) -> Path:
    """Run the default scenario and render its flight as an MP4."""
    center = Vec3(0.0, 0.0, 3.0)
    radius = 2.5
    if method == "orbit":
        waypoints = plan_orbit(center, 8.0, 6.0, 24)
    elif method == "lawnmower":
        waypoints = plan_lawnmower((20.0, 20.0), 8.0, 2.0)
    else:
        raise ValueError(f"unknown method: {method}")
    result = KinematicUAVSimulator(
        max_speed=speed,
        obstacles=[SphereObstacle(center, radius)],
    ).run(waypoints)
    renderer = SyntheticSimulator(SyntheticScene(center, radius))
    frames = []
    for state in result.states:
        camera_yaw = np.arctan2(
            center.y - state.pose.position.y,
            center.x - state.pose.position.x,
        )
        camera_pose = Pose(state.pose.position, yaw=float(camera_yaw))
        frames.append(renderer.render(camera_pose))
    return create_flight_video(
        result, waypoints, center, radius, output_path, fps=fps, camera_frames=frames
    )
