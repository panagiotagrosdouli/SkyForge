# SkyForge ROS 2 integration

This package streams the existing SkyForge kinematic simulation into ROS 2 topics that can be visualized in RViz2.

## Build

From a sourced ROS 2 workspace:

```bash
cd ~/ros2_ws/src
ln -s /path/to/SkyForge/ros2/skyforge_ros2 .
cd ~/ros2_ws
source /opt/ros/$ROS_DISTRO/setup.bash
pip install -e /path/to/SkyForge
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch skyforge_ros2 skyforge_simulation.launch.py method:=orbit speed:=2.0

# Enable conservative overflight avoidance in the software baseline
ros2 launch skyforge_ros2 skyforge_simulation.launch.py method:=orbit avoid_obstacles:=true

# Gazebo Sim world + SkyForge ROS2 node
ros2 launch skyforge_ros2 skyforge_gazebo.launch.py method:=orbit speed:=2.0

# Gazebo + ROS2 + RViz2 dashboard
ros2 launch skyforge_ros2 skyforge_gazebo_rviz.launch.py method:=orbit speed:=2.0

# Use calibrated CameraInfo and RGB SfM in the online reconstruction node
ros2 launch skyforge_ros2 skyforge_gazebo.launch.py method:=orbit reconstruction_mode:=sfm
```

Available topics:

- `/skyforge/uav/pose` (`geometry_msgs/PoseStamped`)
- `/skyforge/uav/path` (`nav_msgs/Path`)
- `/skyforge/uav/status` (`std_msgs/String`)
- `/skyforge/structure` (`visualization_msgs/Marker`)
- `/skyforge/camera/image_raw` (`sensor_msgs/Image`, bridged from Gazebo)
- `/skyforge/camera/camera_info` (`sensor_msgs/CameraInfo`, bridged from Gazebo)

Mission services:

- `/skyforge/mission/start` (`std_srvs/Trigger`)
- `/skyforge/mission/stop` (`std_srvs/Trigger`)
- `/skyforge/mission/reset` (`std_srvs/Trigger`)

Example control:

```bash
ros2 service call /skyforge/mission/stop std_srvs/srv/Trigger
ros2 service call /skyforge/mission/reset std_srvs/srv/Trigger
ros2 service call /skyforge/mission/start std_srvs/srv/Trigger
```

Open RViz2, set the fixed frame to `world`, and add `Path`, `Pose`, and `Marker` displays.

The node is an adapter around the deterministic simulator, so it remains reproducible and does not require flight hardware.

`avoid_obstacles:=true` enables the deterministic spherical-obstacle local
planner. It inserts overflight waypoints before the ROS2 flight states are
published. This is a research baseline for guidance evaluation; a real UAV
must use a 3-D occupancy map, sensor fusion and a flight-controller safety
layer before outdoor deployment.

The Gazebo launch also starts `gazebo/skyforge_world.sdf`, containing a ground plane, a cylindrical target structure, a UAV body and an RGB camera sensor on `/skyforge/camera/image_raw`.

The simulated camera has an explicit `CameraInfo` stream and the mission controller points the camera toward the target structure while the UAV follows the planned path. This makes the Gazebo RGB stream suitable for the proxy reconstruction baseline and, with calibrated OpenCV dependencies, the optional RGB SfM mode.

Camera frames are saved as `frame_00000.npy`, `frame_00001.npy`, ... under `outputs/ros2_frames` and can be passed directly to the SkyForge reconstruction commands.

The Gazebo launch also starts `skyforge_reconstruction_node`, which subscribes to the live camera and pose topics and periodically updates `outputs/ros2_reconstruction.ply`. Status is published on `/skyforge/reconstruction/status`.

In the Gazebo launch, `gazebo_control` is enabled. The mission node calls `/world/skyforge_world/set_pose` for `skyforge_uav`, so the model in Gazebo follows the same waypoint trajectory published to ROS2.

## Real RGB camera

For a USB or MIPI camera exposed as a V4L2 device:

```bash
ros2 launch skyforge_ros2 skyforge_real_camera.launch.py \
  device:=/dev/video0 width:=640 height:=480 fps:=30 \
  camera_info_url:=file:///absolute/path/camera.yaml \
  reconstruction_mode:=sfm
```

Use `use_sim_pose:=true` for a camera-only test. For a real UAV, leave it false and provide `/skyforge/uav/pose` from the flight controller bridge (PX4, ArduPilot/MAVROS or another ROS2 driver). The reconstruction node requires synchronized camera frames and poses for meaningful 3D geometry.

For MAVROS pose integration:

```bash
ros2 launch skyforge_ros2 skyforge_mavros_camera.launch.py \
  device:=/dev/video0 \
  mavros_pose_topic:=/mavros/local_position/pose \
  camera_info_url:=file:///absolute/path/camera.yaml
```

Start MAVROS/PX4 or ArduPilot separately so that the configured pose topic is available. The bridge republishes it as `/skyforge/uav/pose`, consumed by the online reconstruction node.

For native PX4 ROS2 uORB odometry:

```bash
ros2 launch skyforge_ros2 skyforge_px4_camera.launch.py \
  device:=/dev/video0 \
  px4_pose_topic:=/fmu/out/vehicle_odometry \
  camera_info_url:=file:///absolute/path/camera.yaml
```

The PX4 adapter converts PX4 NED/FRD coordinates to ROS ENU/FLU before publishing `/skyforge/uav/pose`.
The PX4 bridge is optional and expects `px4_msgs` from the PX4 ROS 2 interface workspace to be sourced before launching it; it is intentionally not a mandatory dependency of the core Gazebo package.

## Real PX4 SITL + Gazebo profile

For flight dynamics rather than the deterministic `set_pose` baseline, use PX4 SITL's camera-equipped X500 model:

```bash
cd ~/PX4-Autopilot
make px4_sitl gz_x500_depth
```

In a second terminal, source a ROS2 workspace containing `px4_msgs`, start the Micro XRCE-DDS agent on UDP 8888, and launch the SkyForge offboard controller:

```bash
MicroXRCEAgent udp4 -p 8888
ros2 launch skyforge_ros2 skyforge_px4_sitl.launch.py method:=orbit
```

Record the live Gazebo RGB stream to MP4 while the mission runs:

```bash
ros2 launch skyforge_ros2 skyforge_px4_sitl.launch.py \
  method:=orbit record_video:=true video_path:=outputs/px4_camera.mp4
```

The node publishes PX4 `OffboardControlMode`, `TrajectorySetpoint` and `VehicleCommand` messages in NED coordinates, while the pose bridge converts PX4 odometry back to ROS ENU. The camera topic is configurable because PX4 model/topic names can differ:

```bash
ros2 launch skyforge_ros2 skyforge_px4_sitl.launch.py \
  camera_gz_topic:=/world/default/model/x500_depth_0/link/camera_link/sensor/IMX214/image
```

The nodes use ROS 2 sensor-data QoS for camera, `CameraInfo` and PX4 streams. The default parameter file is installed at `share/skyforge_ros2/config/skyforge.yaml`; override individual values in launch files when connecting different hardware.

The PX4 SITL launch also spawns `models/target_structure.sdf` into the running
Gazebo world using `ros_gz_sim create`. This is a real Gazebo static model with
visual and collision geometry, not an RViz-only marker. Disable it only for a
flight-controller test with `spawn_target:=false`.
