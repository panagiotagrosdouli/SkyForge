# PX4 SITL + Gazebo + ROS 2 profile

This profile uses PX4's real SITL flight stack and Gazebo's camera-equipped X500 model. It is separate from the deterministic SkyForge baseline, which is intentionally used for fast reproducible experiments.

## One-command startup

After building the ROS 2 workspace, run the real profile from the repository
root:

```bash
chmod +x scripts/run_px4_sitl.sh
./scripts/run_px4_sitl.sh
```

The runner checks for PX4, `px4_msgs`, ROS 2 and `MicroXRCEAgent`, starts the
agent and PX4 SITL, waits for Gazebo, then launches the SkyForge offboard node.
It cleans up only the processes it started. Override paths or the planner when
needed:

```bash
PX4_DIR=$HOME/PX4-Autopilot \
ROS_WS=$HOME/ros2_px4_ws \
METHOD=lawnmower \
VIDEO_PATH=outputs/px4_lawnmower.mp4 \
./scripts/run_px4_sitl.sh
```

The runner writes `outputs/px4_sitl.log`, `outputs/microxrceagent.log`, RGB
frames and the MP4 recording. It is intended for Ubuntu with the real PX4 and
ROS 2 installations; it does not run inside the portable Python-only baseline.

## Start the real simulation

Terminal 1, PX4 SITL + Gazebo Harmonic:

```bash
cd ~/PX4-Autopilot
make px4_sitl gz_x500_depth
```

Terminal 2, ROS 2 DDS agent:

```bash
MicroXRCEAgent udp4 -p 8888
```

Terminal 3, SkyForge offboard mission:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_px4_ws/install/setup.bash
ros2 launch skyforge_ros2 skyforge_px4_sitl.launch.py method:=orbit
```

To record the real bridged RGB stream as MP4:

```bash
ros2 launch skyforge_ros2 skyforge_px4_sitl.launch.py \
  method:=orbit record_video:=true video_path:=outputs/px4_camera.mp4
```

The offboard node publishes:

- `/fmu/in/offboard_control_mode`
- `/fmu/in/trajectory_setpoint`
- `/fmu/in/vehicle_command`

It consumes PX4 local position and republishes the vehicle pose to `/skyforge/uav/pose` in ROS ENU coordinates. The camera bridge maps the Gazebo RGB image to `/skyforge/camera/image_raw`, maps `CameraInfo` to `/skyforge/camera/camera_info`, and starts the online reconstruction node.

Check the actual camera topic before launching if the model version uses a different name:

```bash
gz topic -l | grep -E 'camera|IMX214|image'
```

Then pass the discovered topic:

```bash
ros2 launch skyforge_ros2 skyforge_px4_sitl.launch.py \
  camera_gz_topic:=/world/default/model/x500_depth_0/link/camera_link/sensor/IMX214/image
```

PX4 requires a continuous offboard proof-of-life stream before arming; the SkyForge node publishes `OffboardControlMode` continuously and sends position setpoints in PX4 NED coordinates.
