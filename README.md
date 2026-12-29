# SkyForge

SkyForge is a reproducible baseline for UAV viewpoint planning, synthetic RGB data collection and colored point-cloud reconstruction. It is intentionally simulator-independent: the baseline runs on a normal Python installation and provides clear extension points for ROS 2, Gazebo, AirSim, Isaac Sim, Open3D or COLMAP.

## Simulation preview

[![SkyForge ROS2/Gazebo simulation preview](https://raw.githubusercontent.com/panagiotagrosdouli/SkyForge/main/docs/demo/skyforge_intro_demo_preview.gif)](docs/demo/skyforge_intro_demo.mp4)

[▶ Open the full MP4 demo](docs/demo/skyforge_intro_demo.mp4)

> The preview is a reproducible software-rendered baseline. A live PX4/Gazebo
> recording is produced by `scripts/run_px4_sitl.sh` on the real ROS2 runtime.

## Real PX4 SITL + Gazebo + ROS 2 run

The repository includes a real, headless CI workflow at
[`.github/workflows/real-px4-sitl.yml`](.github/workflows/real-px4-sitl.yml).
It builds PX4 SITL, Micro XRCE-DDS Agent and the ROS 2 workspace, starts the
Gazebo `gz_x500_mono_cam` vehicle with its RGB sensor, bridges the image through
`ros_gz_image`, records an MP4 and exports a PLY point cloud.

Run it from GitHub Actions with **Actions → Real PX4 SITL simulation → Run
workflow**. The resulting `skyforge-real-px4-sitl` artifact contains:

- `px4_camera.mp4`: RGB frames received from the Gazebo camera through ROS 2;
- `px4_reconstruction.ply`: colored proxy point cloud generated online;
- `px4_sitl.log`, `microxrceagent.log`, `skyforge_ros2.log` and
  `camera_probe.log`: reproducibility diagnostics.

The proxy cloud uses planned orbit poses only when PX4 local pose telemetry is
not available. Therefore the RGB acquisition is real Gazebo/ROS 2 data, while
metric SfM requires measured poses and calibrated camera information.

## Demo video

Generate the MP4 with a short project intro followed by the RGB survey and
online 3D reconstruction demo:

```bash
chmod +x scripts/make_demo_video.sh
./scripts/make_demo_video.sh
```

The output is `outputs/videos/skyforge_intro_demo.mp4`. The rendered segment is
the reproducible software baseline; the real PX4/Gazebo recording is produced
by `scripts/run_px4_sitl.sh` on an Ubuntu ROS2/PX4 machine.

[▶ Watch/download the MP4 demo](docs/demo/skyforge_intro_demo.mp4)

## What is included

- deterministic orbit and lawnmower viewpoint planners;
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
skyforge video --method orbit --output outputs/videos/orbit_simulation.mp4
skyforge video --method orbit --output outputs/videos/skyforge_gazebo_ros2_demo.mp4 --fps 15

# ROS 2 / RViz2 (from a sourced ROS 2 workspace)
ros2 launch skyforge_ros2 skyforge_simulation.launch.py method:=orbit
ros2 launch skyforge_ros2 skyforge_gazebo.launch.py method:=orbit
ros2 launch skyforge_ros2 skyforge_gazebo_rviz.launch.py method:=orbit
```

For real PX4 SITL flight dynamics, see [`px4/README.md`](px4/README.md). The deterministic Gazebo launch remains available as a reproducible baseline; the CI PX4 profile uses `make px4_sitl gz_x500_mono_cam`, real Gazebo RGB topics, Micro XRCE-DDS and ROS 2 offboard setpoints.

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

1. Add a calibrated camera model and replace `reconstruct_proxy` with Open3D or COLMAP.
2. Implement a simulator adapter with the `render`/`capture` contract used by `SyntheticSimulator`.
3. Add collision checking against a scene occupancy map.
4. Add next-best-view and information-gain planning.
5. Add ROS 2 nodes and hardware-in-the-loop tests only after simulation tests are stable.

## Reproducibility

The default configuration is deterministic. Every experiment stores its configuration and metrics in `results.json`. No experimental result is generated or claimed unless the corresponding command is executed.
