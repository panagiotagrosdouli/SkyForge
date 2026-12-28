#!/usr/bin/env bash
set -Eeuo pipefail

# Build a shareable MP4 with a short project intro followed by the reproducible
# SkyForge RGB survey demo. The flight segment is the software-rendered baseline;
# a real PX4 capture can be supplied later with REAL_VIDEO=...

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUTPUT_DIR="${OUTPUT_DIR:-${REPO_ROOT}/outputs/videos}"
OUTPUT="${OUTPUT:-${OUTPUT_DIR}/skyforge_intro_demo.mp4}"
FLIGHT_VIDEO="${FLIGHT_VIDEO:-${OUTPUT_DIR}/skyforge_gazebo_ros2_demo.mp4}"
INTRO_VIDEO="${OUTPUT_DIR}/skyforge_intro_card.mp4"
FPS="${FPS:-15}"
FONT="${FONT:-/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf}"

command -v ffmpeg >/dev/null 2>&1 || { echo "ffmpeg is required" >&2; exit 1; }
command -v python3 >/dev/null 2>&1 || { echo "python3 is required" >&2; exit 1; }
mkdir -p "${OUTPUT_DIR}"

if [[ ! -s "${FLIGHT_VIDEO}" ]]; then
  cd "${REPO_ROOT}"
  python3 -m skyforge.cli video \
    --method orbit \
    --output "${FLIGHT_VIDEO}" \
    --fps "${FPS}"
fi

[[ -f "${FONT}" ]] || FONT="/usr/share/fonts/truetype/liberation2/LiberationSans-Regular.ttf"
[[ -f "${FONT}" ]] || { echo "A TrueType font is required for the intro card" >&2; exit 1; }

ffmpeg -y -loglevel error \
  -f lavfi -i "color=c=#0c1220:s=1000x700:r=${FPS}:d=5" \
  -vf "drawtext=fontfile=${FONT}:text='SKYFORGE':fontcolor=white:fontsize=58:x=(w-text_w)/2:y=145:alpha='if(lt(t,1),t,if(gt(t,4),5-t,1))',drawtext=fontfile=${FONT}:text='UAV RGB DATA COLLECTION':fontcolor=#4cc9f0:fontsize=28:x=(w-text_w)/2:y=250:alpha='if(lt(t,1.2),t/1.2,if(gt(t,4),5-t,1))',drawtext=fontfile=${FONT}:text='ROS2 / GAZEBO / PX4 SITL':fontcolor=#d7e3f4:fontsize=22:x=(w-text_w)/2:y=315:alpha='if(lt(t,1.4),(t-0.2)/1.2,if(gt(t,4),5-t,1))',drawtext=fontfile=${FONT}:text='Trajectory planning - RGB capture - 3D reconstruction':fontcolor=#90be6d:fontsize=18:x=(w-text_w)/2:y=390:alpha='if(lt(t,1.8),(t-0.6)/1.2,if(gt(t,4),5-t,1))'" \
  -c:v libx264 -pix_fmt yuv420p -r "${FPS}" "${INTRO_VIDEO}"

ffmpeg -y -loglevel error \
  -i "${INTRO_VIDEO}" \
  -i "${FLIGHT_VIDEO}" \
  -filter_complex "[0:v]setpts=PTS-STARTPTS[intro];[1:v]setpts=PTS-STARTPTS,scale=1000:700,fps=${FPS},format=yuv420p[flight];[intro][flight]concat=n=2:v=1:a=0[v]" \
  -map "[v]" -c:v libx264 -crf 20 -pix_fmt yuv420p -movflags +faststart "${OUTPUT}"

rm -f "${INTRO_VIDEO}"
echo "${OUTPUT}"
