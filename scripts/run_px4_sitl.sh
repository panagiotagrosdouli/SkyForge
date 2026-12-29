#!/usr/bin/env bash
set -Eeo pipefail

# Start the real PX4 SITL + Gazebo + Micro XRCE-DDS + SkyForge ROS 2 profile.
# Refuse to start when the required runtime is missing.

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
ROS_DISTRO_NAME="${ROS_DISTRO:-jazzy}"
ROS_WS="${ROS_WS:-$HOME/ros2_px4_ws}"
METHOD="${METHOD:-orbit}"
RECORD_VIDEO="${RECORD_VIDEO:-true}"
VIDEO_PATH="${VIDEO_PATH:-outputs/px4_camera.mp4}"
RECONSTRUCTION_MODE="${RECONSTRUCTION_MODE:-proxy}"
PX4_TARGET="${PX4_TARGET:-gz_x500_depth}"
STARTUP_DELAY="${STARTUP_DELAY:-8}"
CAMERA_GZ_TOPIC="${CAMERA_GZ_TOPIC:-}"
CAMERA_INFO_GZ_TOPIC="${CAMERA_INFO_GZ_TOPIC:-}"

px4_pid=""
agent_pid=""
probe_pid=""

die() {
  echo "[SkyForge] ERROR: $*" >&2
  exit 1
}

need_command() {
  command -v "$1" >/dev/null 2>&1 || die "Missing command '$1'. Install/source the real ROS2/PX4 runtime first."
}

cleanup() {
  status=$?
  trap - EXIT INT TERM
  if [[ -n "${probe_pid}" ]] && kill -0 "${probe_pid}" 2>/dev/null; then
    kill "${probe_pid}" 2>/dev/null || true
    wait "${probe_pid}" 2>/dev/null || true
  fi
  if [[ -n "${agent_pid}" ]] && kill -0 "${agent_pid}" 2>/dev/null; then
    kill "${agent_pid}" 2>/dev/null || true
    wait "${agent_pid}" 2>/dev/null || true
  fi
  if [[ -n "${px4_pid}" ]] && kill -0 "${px4_pid}" 2>/dev/null; then
    kill "${px4_pid}" 2>/dev/null || true
    wait "${px4_pid}" 2>/dev/null || true
  fi
  exit "${status}"
}

trap cleanup EXIT INT TERM

[[ -d "${PX4_DIR}" ]] || die "PX4 directory not found: ${PX4_DIR} (set PX4_DIR=...)"
[[ -f "/opt/ros/${ROS_DISTRO_NAME}/setup.bash" ]] || die "ROS2 setup not found: /opt/ros/${ROS_DISTRO_NAME}/setup.bash"
[[ -f "${ROS_WS}/install/setup.bash" ]] || die "ROS2 workspace not built: ${ROS_WS}/install/setup.bash"

source "/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
source "${ROS_WS}/install/setup.bash"
cd "${REPO_ROOT}"
export SKYFORGE_SOURCE="${REPO_ROOT}"
export PYTHONPATH="${REPO_ROOT}${PYTHONPATH:+:${PYTHONPATH}}"

need_command make
need_command MicroXRCEAgent
need_command ros2
ros2 pkg prefix skyforge_ros2 >/dev/null 2>&1 || die "skyforge_ros2 is not installed in ${ROS_WS}"
ros2 pkg prefix px4_msgs >/dev/null 2>&1 || die "px4_msgs is not sourced in ${ROS_WS}"

mkdir -p "$(dirname "${VIDEO_PATH}")" outputs/px4_frames

echo "[SkyForge] Starting Micro XRCE-DDS agent on UDP 8888"
MicroXRCEAgent udp4 -p 8888 > outputs/microxrceagent.log 2>&1 &
agent_pid=$!

echo "[SkyForge] Starting PX4 SITL target ${PX4_TARGET}"
(
  cd "${PX4_DIR}"
  exec make px4_sitl "${PX4_TARGET}"
) > outputs/px4_sitl.log 2>&1 &
px4_pid=$!

echo "[SkyForge] Waiting ${STARTUP_DELAY}s for Gazebo/PX4 startup"
sleep "${STARTUP_DELAY}"

if ! kill -0 "${px4_pid}" 2>/dev/null; then
  echo "[SkyForge] ERROR: PX4 SITL exited before Gazebo became ready"
  tail -n 160 outputs/px4_sitl.log || true
  exit 1
fi

if command -v gz >/dev/null 2>&1; then\n  gz_topics=""\n  for _ in {1..180}; do\n    gz_topics="$(timeout 5s gz topic -l 2>/dev/null || true)"\n    if grep -qE "^/clock$" <<<"$gz_topics" && { [[ -z "${CAMERA_GZ_TOPIC}" ]] || grep -Fqx "${CAMERA_GZ_TOPIC}" <<<"$gz_topics"; }; then\n      break\n    fi\n    sleep 1\n  done\n  echo "[SkyForge] Gazebo topics detected before ROS launch:"\n  grep -E "^/clock$|camera|image|IMX214" <<<"$gz_topics" || true\n  if ! grep -qE "^/clock$" <<<"$gz_topics"; then\n    echo "[SkyForge] ERROR: Gazebo server is not publishing /clock"\n    tail -n 160 outputs/px4_sitl.log || true\n    exit 1\n  fi\nelse\n  echo "[SkyForge] ERROR: gz CLI is not installed; cannot verify Gazebo runtime"\n  tail -n 160 outputs/px4_sitl.log || true\n  exit 1\nfi\n\nif [[ -z "${CAMERA_GZ_TOPIC}" ]] && command -v gz >/dev/null 2>&1; then\n  CAMERA_GZ_TOPIC="$(gz topic -l 2>/dev/null | grep -E "/IMX214/image$|/camera/image$" | head -n 1 || true)"\nfi\nif [[ -z "${CAMERA_INFO_GZ_TOPIC}" && -n "${CAMERA_GZ_TOPIC}" ]]; then
  CAMERA_INFO_GZ_TOPIC="${CAMERA_GZ_TOPIC%/image}/camera_info"
fi
if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
  echo "[SkyForge] Using Gazebo RGB topic: ${CAMERA_GZ_TOPIC}"
else
  echo "[SkyForge] WARNING: no Gazebo RGB topic detected; launch default will be used"
fi
if [[ -n "${CAMERA_INFO_GZ_TOPIC}" ]]; then
  echo "[SkyForge] Using Gazebo CameraInfo topic: ${CAMERA_INFO_GZ_TOPIC}"
fi

echo "[SkyForge] Starting SkyForge offboard mission (${METHOD})"
launch_args=(
  "method:=${METHOD}"
  "reconstruction_mode:=${RECONSTRUCTION_MODE}"
  "record_video:=${RECORD_VIDEO}"
  "video_path:=${VIDEO_PATH}"
)
[[ -n "${CAMERA_GZ_TOPIC}" ]] && launch_args+=("camera_gz_topic:=${CAMERA_GZ_TOPIC}")
[[ -n "${CAMERA_INFO_GZ_TOPIC}" ]] && launch_args+=("camera_info_gz_topic:=${CAMERA_INFO_GZ_TOPIC}")

(
  sleep 10
  echo "[SkyForge probe] Gazebo topics:"
  if command -v gz >/dev/null 2>&1; then
    gz topic -l 2>&1 | grep -E 'camera|image|IMX214' || true
    if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
      echo "[SkyForge probe] Gazebo topic info for ${CAMERA_GZ_TOPIC}:"
      timeout 10s gz topic -i -t "${CAMERA_GZ_TOPIC}" 2>&1 || true
    fi
  else
    echo "[SkyForge probe] gz command is not installed"
  fi
  echo "[SkyForge probe] ROS 2 topics:"
  ros2 topic list 2>&1 || true
  if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
    echo "[SkyForge probe] ROS 2 image rate for ${CAMERA_GZ_TOPIC}:"
    timeout 15s ros2 topic hz "${CAMERA_GZ_TOPIC}" 2>&1 || true
  fi
) > outputs/camera_probe.log 2>&1 &
probe_pid=$!

ros2 launch skyforge_ros2 skyforge_px4_sitl.launch.py \
  "${launch_args[@]}"
 <<<"${gz_topics}"; then
      break
    fi
    sleep 1
  done
  echo "[SkyForge] Gazebo topics detected before ROS launch:"
  grep -E '^/clock$|camera|image|IMX214' <<<"${gz_topics}" || true
  if ! grep -qE '^/clock && command -v gz >/dev/null 2>&1; then
  CAMERA_GZ_TOPIC="$(gz topic -l 2>/dev/null | grep -E '/IMX214/image$|/camera/image$' | head -n 1 || true)"
fi
if [[ -z "${CAMERA_INFO_GZ_TOPIC}" && -n "${CAMERA_GZ_TOPIC}" ]]; then
  CAMERA_INFO_GZ_TOPIC="${CAMERA_GZ_TOPIC%/image}/camera_info"
fi
if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
  echo "[SkyForge] Using Gazebo RGB topic: ${CAMERA_GZ_TOPIC}"
else
  echo "[SkyForge] WARNING: no Gazebo RGB topic detected; launch default will be used"
fi
if [[ -n "${CAMERA_INFO_GZ_TOPIC}" ]]; then
  echo "[SkyForge] Using Gazebo CameraInfo topic: ${CAMERA_INFO_GZ_TOPIC}"
fi

echo "[SkyForge] Starting SkyForge offboard mission (${METHOD})"
launch_args=(
  "method:=${METHOD}"
  "reconstruction_mode:=${RECONSTRUCTION_MODE}"
  "record_video:=${RECORD_VIDEO}"
  "video_path:=${VIDEO_PATH}"
)
[[ -n "${CAMERA_GZ_TOPIC}" ]] && launch_args+=("camera_gz_topic:=${CAMERA_GZ_TOPIC}")
[[ -n "${CAMERA_INFO_GZ_TOPIC}" ]] && launch_args+=("camera_info_gz_topic:=${CAMERA_INFO_GZ_TOPIC}")

(
  sleep 10
  echo "[SkyForge probe] Gazebo topics:"
  if command -v gz >/dev/null 2>&1; then
    gz topic -l 2>&1 | grep -E 'camera|image|IMX214' || true
    if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
      echo "[SkyForge probe] Gazebo topic info for ${CAMERA_GZ_TOPIC}:"
      timeout 10s gz topic -i -t "${CAMERA_GZ_TOPIC}" 2>&1 || true
    fi
  else
    echo "[SkyForge probe] gz command is not installed"
  fi
  echo "[SkyForge probe] ROS 2 topics:"
  ros2 topic list 2>&1 || true
  if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
    echo "[SkyForge probe] ROS 2 image rate for ${CAMERA_GZ_TOPIC}:"
    timeout 15s ros2 topic hz "${CAMERA_GZ_TOPIC}" 2>&1 || true
  fi
) > outputs/camera_probe.log 2>&1 &
probe_pid=$!

ros2 launch skyforge_ros2 skyforge_px4_sitl.launch.py \
  "${launch_args[@]}"
 <<<"${gz_topics}"; then
    echo "[SkyForge] ERROR: Gazebo server is not publishing /clock"
    tail -n 160 outputs/px4_sitl.log || true
    exit 1
  fi
else
  echo "[SkyForge] ERROR: gz CLI is not installed; cannot verify Gazebo runtime"
  tail -n 160 outputs/px4_sitl.log || true
  exit 1
fi

if [[ -z "${CAMERA_GZ_TOPIC}" ]] && command -v gz >/dev/null 2>&1; then
  CAMERA_GZ_TOPIC="$(gz topic -l 2>/dev/null | grep -E '/IMX214/image$|/camera/image$' | head -n 1 || true)"
fi
if [[ -z "${CAMERA_INFO_GZ_TOPIC}" && -n "${CAMERA_GZ_TOPIC}" ]]; then
  CAMERA_INFO_GZ_TOPIC="${CAMERA_GZ_TOPIC%/image}/camera_info"
fi
if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
  echo "[SkyForge] Using Gazebo RGB topic: ${CAMERA_GZ_TOPIC}"
else
  echo "[SkyForge] WARNING: no Gazebo RGB topic detected; launch default will be used"
fi
if [[ -n "${CAMERA_INFO_GZ_TOPIC}" ]]; then
  echo "[SkyForge] Using Gazebo CameraInfo topic: ${CAMERA_INFO_GZ_TOPIC}"
fi

echo "[SkyForge] Starting SkyForge offboard mission (${METHOD})"
launch_args=(
  "method:=${METHOD}"
  "reconstruction_mode:=${RECONSTRUCTION_MODE}"
  "record_video:=${RECORD_VIDEO}"
  "video_path:=${VIDEO_PATH}"
)
[[ -n "${CAMERA_GZ_TOPIC}" ]] && launch_args+=("camera_gz_topic:=${CAMERA_GZ_TOPIC}")
[[ -n "${CAMERA_INFO_GZ_TOPIC}" ]] && launch_args+=("camera_info_gz_topic:=${CAMERA_INFO_GZ_TOPIC}")

(
  sleep 10
  echo "[SkyForge probe] Gazebo topics:"
  if command -v gz >/dev/null 2>&1; then
    gz topic -l 2>&1 | grep -E 'camera|image|IMX214' || true
    if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
      echo "[SkyForge probe] Gazebo topic info for ${CAMERA_GZ_TOPIC}:"
      timeout 10s gz topic -i -t "${CAMERA_GZ_TOPIC}" 2>&1 || true
    fi
  else
    echo "[SkyForge probe] gz command is not installed"
  fi
  echo "[SkyForge probe] ROS 2 topics:"
  ros2 topic list 2>&1 || true
  if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
    echo "[SkyForge probe] ROS 2 image rate for ${CAMERA_GZ_TOPIC}:"
    timeout 15s ros2 topic hz "${CAMERA_GZ_TOPIC}" 2>&1 || true
  fi
) > outputs/camera_probe.log 2>&1 &
probe_pid=$!

ros2 launch skyforge_ros2 skyforge_px4_sitl.launch.py \
  "${launch_args[@]}"
 <<<"$gz_topics" && { [[ -z "${CAMERA_GZ_TOPIC}" ]] || grep -Fqx "${CAMERA_GZ_TOPIC}" <<<"${gz_topics}"; }; then
      break
    fi
    sleep 1
  done
  echo "[SkyForge] Gazebo topics detected before ROS launch:"
  grep -E '^/clock$|camera|image|IMX214' <<<"$gz_topics" || true
  if ! grep -qE '^/clock$' <<<"$gz_topics"; then
    echo "[SkyForge] ERROR: Gazebo server is not publishing /clock"
    tail -n 160 outputs/px4_sitl.log || true
    exit 1
  fi
else
  echo "[SkyForge] ERROR: gz CLI is not installed; cannot verify Gazebo runtime"
  tail -n 160 outputs/px4_sitl.log || true
  exit 1
fi

if [[ -z "${CAMERA_GZ_TOPIC}" ]] && command -v gz >/dev/null 2>&1; then
  CAMERA_GZ_TOPIC="$(gz topic -l 2>/dev/null | grep -E '/IMX214/image$|/camera/image$' | head -n 1 || true)"
fi
if [[ -z "${CAMERA_INFO_GZ_TOPIC}" && -n "${CAMERA_GZ_TOPIC}" ]]; then
  CAMERA_INFO_GZ_TOPIC="${CAMERA_GZ_TOPIC%/image}/camera_info"
fi
if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
  echo "[SkyForge] Using Gazebo RGB topic: ${CAMERA_GZ_TOPIC}"
else
  echo "[SkyForge] WARNING: no Gazebo RGB topic detected; launch default will be used"
fi
if [[ -n "${CAMERA_INFO_GZ_TOPIC}" ]]; then
  echo "[SkyForge] Using Gazebo CameraInfo topic: ${CAMERA_INFO_GZ_TOPIC}"
fi

echo "[SkyForge] Starting SkyForge offboard mission (${METHOD})"
launch_args=(
  "method:=${METHOD}"
  "reconstruction_mode:=${RECONSTRUCTION_MODE}"
  "record_video:=${RECORD_VIDEO}"
  "video_path:=${VIDEO_PATH}"
)
[[ -n "${CAMERA_GZ_TOPIC}" ]] && launch_args+=("camera_gz_topic:=${CAMERA_GZ_TOPIC}")
[[ -n "${CAMERA_INFO_GZ_TOPIC}" ]] && launch_args+=("camera_info_gz_topic:=${CAMERA_INFO_GZ_TOPIC}")

(
  sleep 10
  echo "[SkyForge probe] Gazebo topics:"
  if command -v gz >/dev/null 2>&1; then
    gz topic -l 2>&1 | grep -E 'camera|image|IMX214' || true
    if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
      echo "[SkyForge probe] Gazebo topic info for ${CAMERA_GZ_TOPIC}:"
      timeout 10s gz topic -i -t "${CAMERA_GZ_TOPIC}" 2>&1 || true
    fi
  else
    echo "[SkyForge probe] gz command is not installed"
  fi
  echo "[SkyForge probe] ROS 2 topics:"
  ros2 topic list 2>&1 || true
  if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
    echo "[SkyForge probe] ROS 2 image rate for ${CAMERA_GZ_TOPIC}:"
    timeout 15s ros2 topic hz "${CAMERA_GZ_TOPIC}" 2>&1 || true
  fi
) > outputs/camera_probe.log 2>&1 &
probe_pid=$!

ros2 launch skyforge_ros2 skyforge_px4_sitl.launch.py \
  "${launch_args[@]}"
 <<<"${gz_topics}"; then
      break
    fi
    sleep 1
  done
  echo "[SkyForge] Gazebo topics detected before ROS launch:"
  grep -E '^/clock$|camera|image|IMX214' <<<"${gz_topics}" || true
  if ! grep -qE '^/clock && command -v gz >/dev/null 2>&1; then
  CAMERA_GZ_TOPIC="$(gz topic -l 2>/dev/null | grep -E '/IMX214/image$|/camera/image$' | head -n 1 || true)"
fi
if [[ -z "${CAMERA_INFO_GZ_TOPIC}" && -n "${CAMERA_GZ_TOPIC}" ]]; then
  CAMERA_INFO_GZ_TOPIC="${CAMERA_GZ_TOPIC%/image}/camera_info"
fi
if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
  echo "[SkyForge] Using Gazebo RGB topic: ${CAMERA_GZ_TOPIC}"
else
  echo "[SkyForge] WARNING: no Gazebo RGB topic detected; launch default will be used"
fi
if [[ -n "${CAMERA_INFO_GZ_TOPIC}" ]]; then
  echo "[SkyForge] Using Gazebo CameraInfo topic: ${CAMERA_INFO_GZ_TOPIC}"
fi

echo "[SkyForge] Starting SkyForge offboard mission (${METHOD})"
launch_args=(
  "method:=${METHOD}"
  "reconstruction_mode:=${RECONSTRUCTION_MODE}"
  "record_video:=${RECORD_VIDEO}"
  "video_path:=${VIDEO_PATH}"
)
[[ -n "${CAMERA_GZ_TOPIC}" ]] && launch_args+=("camera_gz_topic:=${CAMERA_GZ_TOPIC}")
[[ -n "${CAMERA_INFO_GZ_TOPIC}" ]] && launch_args+=("camera_info_gz_topic:=${CAMERA_INFO_GZ_TOPIC}")

(
  sleep 10
  echo "[SkyForge probe] Gazebo topics:"
  if command -v gz >/dev/null 2>&1; then
    gz topic -l 2>&1 | grep -E 'camera|image|IMX214' || true
    if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
      echo "[SkyForge probe] Gazebo topic info for ${CAMERA_GZ_TOPIC}:"
      timeout 10s gz topic -i -t "${CAMERA_GZ_TOPIC}" 2>&1 || true
    fi
  else
    echo "[SkyForge probe] gz command is not installed"
  fi
  echo "[SkyForge probe] ROS 2 topics:"
  ros2 topic list 2>&1 || true
  if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
    echo "[SkyForge probe] ROS 2 image rate for ${CAMERA_GZ_TOPIC}:"
    timeout 15s ros2 topic hz "${CAMERA_GZ_TOPIC}" 2>&1 || true
  fi
) > outputs/camera_probe.log 2>&1 &
probe_pid=$!

ros2 launch skyforge_ros2 skyforge_px4_sitl.launch.py \
  "${launch_args[@]}"
 <<<"${gz_topics}"; then
    echo "[SkyForge] ERROR: Gazebo server is not publishing /clock"
    tail -n 160 outputs/px4_sitl.log || true
    exit 1
  fi
else
  echo "[SkyForge] ERROR: gz CLI is not installed; cannot verify Gazebo runtime"
  tail -n 160 outputs/px4_sitl.log || true
  exit 1
fi

if [[ -z "${CAMERA_GZ_TOPIC}" ]] && command -v gz >/dev/null 2>&1; then
  CAMERA_GZ_TOPIC="$(gz topic -l 2>/dev/null | grep -E '/IMX214/image$|/camera/image$' | head -n 1 || true)"
fi
if [[ -z "${CAMERA_INFO_GZ_TOPIC}" && -n "${CAMERA_GZ_TOPIC}" ]]; then
  CAMERA_INFO_GZ_TOPIC="${CAMERA_GZ_TOPIC%/image}/camera_info"
fi
if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
  echo "[SkyForge] Using Gazebo RGB topic: ${CAMERA_GZ_TOPIC}"
else
  echo "[SkyForge] WARNING: no Gazebo RGB topic detected; launch default will be used"
fi
if [[ -n "${CAMERA_INFO_GZ_TOPIC}" ]]; then
  echo "[SkyForge] Using Gazebo CameraInfo topic: ${CAMERA_INFO_GZ_TOPIC}"
fi

echo "[SkyForge] Starting SkyForge offboard mission (${METHOD})"
launch_args=(
  "method:=${METHOD}"
  "reconstruction_mode:=${RECONSTRUCTION_MODE}"
  "record_video:=${RECORD_VIDEO}"
  "video_path:=${VIDEO_PATH}"
)
[[ -n "${CAMERA_GZ_TOPIC}" ]] && launch_args+=("camera_gz_topic:=${CAMERA_GZ_TOPIC}")
[[ -n "${CAMERA_INFO_GZ_TOPIC}" ]] && launch_args+=("camera_info_gz_topic:=${CAMERA_INFO_GZ_TOPIC}")

(
  sleep 10
  echo "[SkyForge probe] Gazebo topics:"
  if command -v gz >/dev/null 2>&1; then
    gz topic -l 2>&1 | grep -E 'camera|image|IMX214' || true
    if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
      echo "[SkyForge probe] Gazebo topic info for ${CAMERA_GZ_TOPIC}:"
      timeout 10s gz topic -i -t "${CAMERA_GZ_TOPIC}" 2>&1 || true
    fi
  else
    echo "[SkyForge probe] gz command is not installed"
  fi
  echo "[SkyForge probe] ROS 2 topics:"
  ros2 topic list 2>&1 || true
  if [[ -n "${CAMERA_GZ_TOPIC}" ]]; then
    echo "[SkyForge probe] ROS 2 image rate for ${CAMERA_GZ_TOPIC}:"
    timeout 15s ros2 topic hz "${CAMERA_GZ_TOPIC}" 2>&1 || true
  fi
) > outputs/camera_probe.log 2>&1 &
probe_pid=$!

ros2 launch skyforge_ros2 skyforge_px4_sitl.launch.py \
  "${launch_args[@]}"
