#!/usr/bin/env bash
# Records a clean full-house simulation rosbag2 in hbot_house.world for MRF-FCLV Phase 1.
#
# Usage:
#   ./record_house_sim_bag.sh [output_bag_dir] [headless] [world_file]

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HBOT_WS="${HBOT_WS:-$(cd "$SCRIPT_DIR/../../.." && pwd)}"
BAG_DIR="${1:-$HBOT_WS/bags/mrf_house_static}"
HEADLESS="${2:-true}"
WORLD_FILE="${3:-}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-57}"

source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
source "$HBOT_WS/install/hbot_description/share/hbot_description/package.bash"
source "$HBOT_WS/install/hbot_simulation/share/hbot_simulation/package.bash"

rm -rf "$BAG_DIR"
mkdir -p "$(dirname "$BAG_DIR")"

LAUNCH_ARGS=(x_pose:=-1.0 y_pose:=-4.5 yaw_pose:=0.0 use_sim_time:=true headless:="$HEADLESS")
if [ -n "$WORLD_FILE" ]; then
  LAUNCH_ARGS+=(world:="$WORLD_FILE")
fi

echo "=== Launching Gazebo Sim (world=${WORLD_FILE:-default hbot_house.world}, headless=$HEADLESS, ROS_DOMAIN_ID=$ROS_DOMAIN_ID) ==="
setsid ros2 launch hbot_simulation hbot_house.launch.py "${LAUNCH_ARGS[@]}" \
  > /tmp/mrf_house_sim.log 2>&1 &
SIM_PID=$!

cleanup() {
  if [ -n "${REC_PID:-}" ]; then
    kill -TERM -- "-$REC_PID" 2>/dev/null || true
    sleep 1
  fi
  if [ -n "${SIM_PID:-}" ]; then
    kill -TERM -- "-$SIM_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT

echo "=== Waiting for /ground_truth/odom and /scan ==="
READY=0
for i in $(seq 1 25); do
  if timeout 3 ros2 topic echo /ground_truth/odom --once >/dev/null 2>&1 && \
     timeout 3 ros2 topic echo /scan --once >/dev/null 2>&1; then
    READY=1
    echo "Topics ready after check #$i"
    break
  fi
  sleep 1
done
if [ "$READY" -ne 1 ]; then
  echo "ERROR: /ground_truth/odom or /scan did not become ready in time." >&2
  tail -40 /tmp/mrf_house_sim.log >&2
  exit 1
fi

echo "=== Recording rosbag2 to $BAG_DIR ==="
setsid ros2 bag record -o "$BAG_DIR" \
  --topics /scan /ground_truth/odom /odom /tf /tf_static /clock \
  > /tmp/mrf_house_rec.log 2>&1 &
REC_PID=$!

sleep 2
echo "=== Running hbot_house patrol driver (timeout 240s) ==="
timeout 240 python3 "$SCRIPT_DIR/house_patrol_driver.py" --ros-args -p use_sim_time:=true

echo "=== Stopping recorder cleanly ==="
kill -TERM -- "-$REC_PID" 2>/dev/null || true
sleep 2
wait "$REC_PID" 2>/dev/null || true
unset REC_PID

kill -TERM -- "-$SIM_PID" 2>/dev/null || true
sleep 2
unset SIM_PID
trap - EXIT

echo "=== Recorded Bag Summary ==="
ros2 bag info "$BAG_DIR"
