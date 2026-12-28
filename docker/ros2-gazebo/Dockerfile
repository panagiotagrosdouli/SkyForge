FROM ros:jazzy-ros-base

SHELL ["/bin/bash", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros-gz-sim \
    ros-jazzy-ros-gz-bridge \
    ros-jazzy-rviz2 \
    ros-jazzy-v4l2-camera \
    ros-jazzy-cv-bridge \
    python3-pip \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/skyforge
COPY . /opt/skyforge
ENV PYTHONPATH=/opt/skyforge
ENV SKYFORGE_SOURCE=/opt/skyforge
RUN pip3 install --break-system-packages -e ".[vision,plots]"

WORKDIR /opt/skyforge/ros2
RUN source /opt/ros/jazzy/setup.bash && \
    mkdir -p /opt/ros2_ws/src && \
    cp -r /opt/skyforge/ros2/skyforge_ros2 /opt/ros2_ws/src/ && \
    cd /opt/ros2_ws && colcon build --symlink-install

ENTRYPOINT ["/bin/bash", "-lc"]
CMD ["source /opt/ros/jazzy/setup.bash && source /opt/ros2_ws/install/setup.bash && ros2 launch skyforge_ros2 skyforge_gazebo.launch.py headless:=true"]
