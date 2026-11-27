#!/usr/bin/env bash
# Records the full ~52 m closed-loop ICISN benchmark rosbag2 in icisn_benchmark.world.
#
# Usage:
#   ./record_icisn_sim_bag.sh [output_bag_dir] [headless]
#
# Example:
#   ./record_icisn_sim_bag.sh ~/bags/icisn_sim_loop true

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HBOT_WS="${HBOT_WS:-$(cd "$SCRIPT_DIR/../../.." && pwd)}"
BAG_DIR="${1:-$HBOT_WS/bags/icisn_sim_loop}"
HEADLESS="${2:-true}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-49}"

source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
source "$HBOT_WS/install/setup.bash"

WORLD_PATH="$(ros2 pkg prefix hbot_simulation)/share/hbot_simulation/worlds/icisn_benchmark.world"

rm -rf "$BAG_DIR"
mkdir -p "$(dirname "$BAG_DIR")"

echo "=== Launching icisn_benchmark.world (headless=$HEADLESS) ==="
setsid ros2 launch hbot_simulation hbot_house.launch.py \
  world:="$WORLD_PATH" \
  x_pose:=0.0 y_pose:=-0.9 yaw_pose:=0.0 \
  use_sim_time:=true headless:="$HEADLESS" \
  > /tmp/icisn_sim_world.log 2>&1 &
SIM_PID=$!

cleanup() {
  if [ -n "${REC_PID:-}" ]; then
    kill -TERM -- "-$REC_PID" 2>/dev/null || true
  fi
  kill -TERM -- "-$SIM_PID" 2>/dev/null || true
}
trap cleanup EXIT

sleep 10

echo "=== Recording rosbag2 to $BAG_DIR ==="
setsid ros2 bag record -o "$BAG_DIR" \
  --topics /ground_truth/odom /odom /imu /scan /clock \
  > /tmp/icisn_sim_rec.log 2>&1 &
REC_PID=$!

sleep 2
echo "=== Running closed-loop waypoint patrol (~52 m) ==="
ros2 run hbot_odometry_fusion waypoint_driver --ros-args -p use_sim_time:=true

echo "=== Stopping recorder cleanly ==="
kill -TERM -- "-$REC_PID" 2>/dev/null || true
sleep 2
wait "$REC_PID" 2>/dev/null || true
unset REC_PID

kill -TERM -- "-$SIM_PID" 2>/dev/null || true
sleep 2
trap - EXIT

echo "=== Recorded Bag Summary ==="
ros2 bag info "$BAG_DIR" | grep -E "Duration|Messages|Topic:"
