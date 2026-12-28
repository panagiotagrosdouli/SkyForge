from setuptools import setup

package_name = "skyforge_ros2"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/skyforge_ros2"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", [
            "launch/skyforge_simulation.launch.py",
            "launch/skyforge_gazebo.launch.py",
            "launch/skyforge_real_camera.launch.py",
            "launch/skyforge_mavros_camera.launch.py",
            "launch/skyforge_px4_camera.launch.py",
            "launch/skyforge_gazebo_rviz.launch.py",
            "launch/skyforge_px4_sitl.launch.py",
        ]),
        (f"share/{package_name}/rviz", ["rviz/skyforge.rviz"]),
        (f"share/{package_name}/worlds", ["worlds/skyforge_world.sdf"]),
        (f"share/{package_name}/models", ["models/target_structure.sdf"]),
        (f"share/{package_name}/config", ["config/skyforge.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "skyforge_sim_node = skyforge_ros2.sim_node:main",
            "skyforge_reconstruction_node = skyforge_ros2.reconstruction_node:main",
            "skyforge_pose_bridge = skyforge_ros2.pose_bridge_node:main",
            "skyforge_px4_pose_bridge = skyforge_ros2.px4_pose_bridge_node:main",
            "skyforge_px4_offboard = skyforge_ros2.px4_offboard_node:main",
            "skyforge_rgb_video = skyforge_ros2.rgb_video_node:main",
        ],
    },
)
