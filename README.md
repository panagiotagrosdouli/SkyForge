# SkyForge

SkyForge is a reproducible baseline for UAV viewpoint planning, synthetic RGB data collection and colored point-cloud reconstruction. It is intentionally simulator-independent: the baseline runs on a normal Python installation and provides clear extension points for ROS 2, Gazebo, AirSim, Isaac Sim, Open3D or COLMAP.

## What is included

- deterministic orbit and lawnmower viewpoint planners;
- deterministic spherical-obstacle avoidance for the software baseline;
- waypoint-following kinematic UAV simulation with telemetry and collision detection;
- 3D MP4 flight-video rendering with planned/actual trajectory, camera axis and live RGB inset;
- optional ROS 2 node and RViz2 topics for the same simulation;
- Gazebo Sim world with target structure, UAV body and RGB camera sensor;
- Gazebo-to-ROS2 RGB image bridge with `.npy` frame capture;
- online ROS2 reconstruction node that updates a PLY cloud during flight;
- ROS2 mission start/stop/reset services;
- real USB/MIPI RGB camera launch with V4L2 and calibration support;
- MAVROS pose bridge for real UAV integration;
- native PX4 VehicleOdometry bridge with NED/FRD to ENU/FLU conversion;
- PX4 SITL offboard profile with real X500 flight dynamics and RGB camera bridge;
- a lightweight synthetic scene renderer for RGB frames;
- a baseline colored point-cloud reconstruction and ASCII PLY export;
- trajectory and reconstruction metrics;
- optional RGB-only two-view SfM with OpenCV;
- pose CSV exports and PNG experiment reports;
- an end-to-end experiment comparing both planners;
- unit tests and a CI workflow.

The proxy reconstruction is a software baseline, not metric structure-from-motion. It must be replaced or supplemented by calibrated multi-view reconstruction when real simulator or camera data are available.

## Quick start

```bash
python -m venv .venv
source .venv/bin/activate
pip install -e ".[dev]"
pytest
skyforge experiment --output outputs/baseline
skyforge plan --method orbit --output outputs/orbit/poses.csv
skyforge reconstruct outputs/baseline/orbit/frames --mode proxy --output outputs/orbit.ply
skyforge report outputs/baseline/results.json --output outputs/baseline/report.png
skyforge simulate --method orbit --output outputs/simulation
skyforge simulate --method orbit --avoid-obstacles --output outputs/simulation_safe
skyforge video --method orbit --output outputs/videos/orbit_simulation.mp4
skyforge video --method orbit --output outputs/videos/skyforge_gazebo_ros2_demo.mp4 --fps 15

# ROS 2 / RViz2 (from a sourced ROS 2 workspace)
ros2 launch skyforge_ros2 skyforge_simulation.launch.py method:=orbit
ros2 launch skyforge_ros2 skyforge_gazebo.launch.py method:=orbit
ros2 launch skyforge_ros2 skyforge_gazebo_rviz.launch.py method:=orbit
```

For real PX4 SITL flight dynamics, see [`px4/README.md`](px4/README.md). The deterministic Gazebo launch remains available as a reproducible baseline; the PX4 profile uses `make px4_sitl gz_x500_depth` and ROS 2 offboard setpoints.

On Ubuntu with PX4, ROS 2 Jazzy, `px4_msgs` and `MicroXRCEAgent` installed,
the real profile can be started with `./scripts/run_px4_sitl.sh`. The script
performs dependency checks and refuses to claim a real SITL run when the
required runtime is unavailable.

The complete machine setup and live-simulation workflow is documented in
[`docs/real_simulation.md`](docs/real_simulation.md). A new user can prepare
the `px4_msgs` colcon workspace with `./scripts/setup_px4_ros2_ws.sh`, then
start PX4, Gazebo, ROS2, reconstruction and MP4 recording with
`./scripts/run_px4_sitl.sh`.

The experiment writes `results.json`, `metrics.csv`, captured `.npy` RGB frames and `orbit.ply`/`lawnmower.ply` under the selected output directory.

## Architecture

```text
config.py       typed experiment configuration and poses
planning.py     deterministic trajectory generation
simulation.py   simulator-independent RGB baseline
flight.py       waypoint following, dynamics loop and collision checks
reconstruction.py  point-cloud baseline and PLY export
metrics.py      trajectory and point-cloud evaluation
experiment.py   reproducible end-to-end comparison
cli.py          command-line entry point
camera.py       pinhole camera model
sfm.py          optional OpenCV RGB-only reconstruction
report.py       optional matplotlib report generation
```

## Extension roadmap

1. Replace `reconstruct_proxy` with calibrated Open3D/COLMAP experiments and report reconstruction error against ground truth.
2. Connect depth/LiDAR sensor data to a 3-D occupancy map and replace the spherical avoidance baseline with a replanning controller.
3. Add next-best-view and information-gain planning on top of the existing orbit/lawnmower comparison.
4. Add hardware-in-the-loop tests and real-camera calibration validation.

## Reproducibility

The default configuration is deterministic. Every experiment stores its configuration and metrics in `results.json`. No experimental result is generated or claimed unless the corresponding command is executed.
