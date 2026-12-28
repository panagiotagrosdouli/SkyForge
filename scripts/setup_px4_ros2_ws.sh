#!/usr/bin/env bash
set -Eeuo pipefail

# Prepare a ROS 2 workspace containing px4_msgs and the SkyForge ROS 2 package.
# This script does not install PX4 or ROS itself; it makes the repository's
# integration reproducible after those system prerequisites are installed.

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_DISTRO_NAME="${ROS_DISTRO:-jazzy}"
ROS_WS="${ROS_WS:-$HOME/ros2_px4_ws}"
PX4_MSGS_BRANCH="${PX4_MSGS_BRANCH:-main}"
PX4_MSGS_URL="${PX4_MSGS_URL:-https://github.com/PX4/px4_msgs.git}"

die() {
  echo "[SkyForge] ERROR: $*" >&2
  exit 1
}

[[ -f "/opt/ros/${ROS_DISTRO_NAME}/setup.bash" ]] || die "ROS2 setup not found: /opt/ros/${ROS_DISTRO_NAME}/setup.bash"
command -v git >/dev/null 2>&1 || die "git is required"
command -v colcon >/dev/null 2>&1 || die "colcon is required"

source "/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
mkdir -p "${ROS_WS}/src"

px4_msgs_dir="${ROS_WS}/src/px4_msgs"
if [[ ! -e "${px4_msgs_dir}" ]]; then
  git clone --branch "${PX4_MSGS_BRANCH}" --depth 1 "${PX4_MSGS_URL}" "${px4_msgs_dir}"
elif [[ ! -d "${px4_msgs_dir}/.git" ]]; then
  die "${px4_msgs_dir} exists but is not a git checkout"
fi

skyforge_link="${ROS_WS}/src/skyforge_ros2"
if [[ -e "${skyforge_link}" && ! -L "${skyforge_link}" ]]; then
  die "${skyforge_link} exists and is not the SkyForge symlink"
fi
ln -sfn "${REPO_ROOT}/ros2/skyforge_ros2" "${skyforge_link}"

python3 -m pip install -e "${REPO_ROOT}"

if command -v rosdep >/dev/null 2>&1; then
  rosdep install --from-paths "${ROS_WS}/src" --ignore-src -r -y
fi

cd "${ROS_WS}"
colcon build --symlink-install

echo
echo "[SkyForge] Workspace ready: ${ROS_WS}"
echo "[SkyForge] Next: source ${ROS_WS}/install/setup.bash"
echo "[SkyForge] Then:  cd ${REPO_ROOT} && ./scripts/run_px4_sitl.sh"
