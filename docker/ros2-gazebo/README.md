# ROS2 + Gazebo container

Build from the SkyForge repository root:

```bash
docker build -f docker/ros2-gazebo/Dockerfile -t skyforge-ros2-gazebo .
docker run --rm -it --net=host skyforge-ros2-gazebo
```

The container starts Gazebo Sim in headless mode with the SkyForge world, RGB bridge, ROS2 simulation node and online reconstruction. For GUI rendering, pass the host display and X11 socket according to your operating system and override the command with `headless:=false`; headless mode still publishes simulation topics.
