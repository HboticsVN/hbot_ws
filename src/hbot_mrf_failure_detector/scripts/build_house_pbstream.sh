#!/usr/bin/env bash
# Builds a Cartographer .pbstream map from a recorded rosbag2 (e.g. bags/mrf_house_static).
#
# Usage:
#   ./build_house_pbstream.sh [bag_dir] [output_pbstream] [rate]
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HBOT_WS="${HBOT_WS:-$(cd "$SCRIPT_DIR/../../.." && pwd)}"
BAG_DIR="${1:-$HBOT_WS/bags/mrf_house_static}"
OUT_PB="${2:-$HBOT_WS/src/hbot_mrf_failure_detector/maps/hbot_house.pbstream}"
RATE="${3:-4.0}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-67}"

source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
source "$HBOT_WS/install/hbot_mrf_failure_detector/share/hbot_mrf_failure_detector/package.bash"

CONFIG_DIR="$(ros2 pkg prefix hbot_mrf_failure_detector)/share/hbot_mrf_failure_detector/config"
mkdir -p "$(dirname "$OUT_PB")"
rm -f "$OUT_PB"

echo "=== Starting cartographer_node (mapping mode) ==="
setsid ros2 run cartographer_ros cartographer_node \
  -configuration_directory "$CONFIG_DIR" \
  -configuration_basename carto_mapping.lua \
  --ros-args -p use_sim_time:=true \
  > /tmp/carto_build_pbstream.log 2>&1 &
CARTO_PID=$!

cleanup() {
  kill -TERM -- "-$CARTO_PID" 2>/dev/null || true
}
trap cleanup EXIT

sleep 3
if ! kill -0 "$CARTO_PID" 2>/dev/null; then
  echo "ERROR: cartographer_node exited early." >&2
  tail -30 /tmp/carto_build_pbstream.log >&2
  exit 1
fi

echo "=== Replaying bag $BAG_DIR at ${RATE}x ==="
ros2 bag play "$BAG_DIR" --clock --rate "$RATE" --topics /scan /odom /tf /tf_static /clock

echo "=== Finishing trajectory 0 ==="
timeout 15 ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}"
sleep 2

echo "=== Writing pbstream to $OUT_PB ==="
timeout 15 ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
  "{filename: '$OUT_PB', include_unfinished_submaps: true}"

sleep 1
kill -TERM -- "-$CARTO_PID" 2>/dev/null || true
wait "$CARTO_PID" 2>/dev/null || true
trap - EXIT

if [ ! -s "$OUT_PB" ]; then
  echo "ERROR: pbstream file was not created or is empty: $OUT_PB" >&2
  tail -30 /tmp/carto_build_pbstream.log >&2
  exit 1
fi
echo "=== Success ==="
ls -lh "$OUT_PB"
