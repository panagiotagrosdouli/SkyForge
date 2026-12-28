# Real PX4 + ROS 2 + Gazebo simulation

This is the hardware-like execution path. It uses PX4 SITL's real flight
controller and Gazebo Sim's X500 model, while SkyForge supplies the mission,
camera bridge, online reconstruction and MP4 recorder.

```text
PX4 SITL + Gazebo Harmonic
          │ uXRCE-DDS / UDP 8888
          ▼
      px4_msgs  ◄── SkyForge PX4 offboard node
          │
          ├── VehicleOdometry → ROS ENU pose
          └── Gazebo RGB + CameraInfo → ROS2 → reconstruction + MP4
```

## Prerequisites

Use Ubuntu with a supported ROS 2/Gazebo combination. Install PX4 according to
the [official PX4 Gazebo documentation](https://docs.px4.io/main/en/sim_gazebo_gz/)
and install ROS 2 Jazzy. The repository does not bundle PX4 itself because PX4
is a separate flight-controller source tree and build system.

Required commands:

```bash
command -v ros2
command -v colcon
command -v gz
command -v MicroXRCEAgent
```

## Build the ROS 2 workspace

From the SkyForge repository root:

```bash
chmod +x scripts/setup_px4_ros2_ws.sh scripts/run_px4_sitl.sh
./scripts/setup_px4_ros2_ws.sh
source ~/ros2_px4_ws/install/setup.bash
```

`px4_msgs` must match the PX4 branch being used. Override the branch before
running the setup script when necessary:

```bash
PX4_MSGS_BRANCH=release/1.15 ./scripts/setup_px4_ros2_ws.sh
```

## Start the complete simulation

```bash
./scripts/run_px4_sitl.sh
```

The runner starts `MicroXRCEAgent`, launches
`make px4_sitl gz_x500_depth`, waits for Gazebo and starts
`skyforge_px4_sitl.launch.py`. It auto-detects the common Gazebo RGB and
CameraInfo topics; custom topic names can be forced with `CAMERA_GZ_TOPIC` and
`CAMERA_INFO_GZ_TOPIC`. The launch also spawns the real static
`target_structure.sdf` model into Gazebo, including visual and collision geometry.
The default run records:

- Gazebo RGB frames under `outputs/px4_frames/`;
- a live MP4 at `outputs/px4_camera.mp4`;
- an online proxy point cloud at `outputs/px4_reconstruction.ply`;
- PX4 and agent logs under `outputs/`.

To select the lawnmower mission:

```bash
METHOD=lawnmower VIDEO_PATH=outputs/px4_lawnmower.mp4 ./scripts/run_px4_sitl.sh
```

To inspect the live image and topics:

```bash
ros2 topic list | grep -E 'camera|skyforge|fmu'
ros2 topic hz /skyforge/camera/image_raw
ros2 topic echo --once /skyforge/uav/pose
```

## What is and is not claimed

The repository contains the real PX4 offboard integration and the launch
configuration, but a full PX4 runtime requires the external PX4 checkout,
Gazebo installation and `px4_msgs` workspace on the machine that runs it. The
portable Python experiment and the CI Gazebo smoke test are separate validation
layers; they are not substitutes for the PX4 SITL flight-dynamics run.

## Reference implementations used for the integration

- [PX4 Gazebo Sim](https://github.com/PX4/PX4-Autopilot/tree/main/docs/en/sim_gazebo_gz): official `gz_x500_depth` SITL model.
- [PX4 ROS 2 interface](https://github.com/PX4/px4_ros_com): official `px4_msgs`/offboard patterns and NED frame conventions.
- [ros_gz_bridge](https://github.com/gazebosim/ros_gz/tree/ros2/ros_gz_bridge): official Gazebo Transport ↔ ROS 2 image bridge pattern.
- [active_mapping_3D](https://github.com/DREAMS-lab/active_mapping_3D): related PX4/Gazebo active 3D reconstruction architecture with orbit/NBV experiments.
- [rtabmap_slam_drone_px4_sitl](https://github.com/imsafwan/rtabmap_slam_drone_px4_sitl): related PX4/Gazebo RGB/depth/IMU bridge and SLAM workflow.
