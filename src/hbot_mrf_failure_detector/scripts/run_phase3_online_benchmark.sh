#!/usr/bin/env bash
# Automated headless Phase 3 online benchmark: Gazebo Sim 8 + nav2_amcl + mrf_failure_detector_node.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HBOT_WS="${HBOT_WS:-$(cd "$SCRIPT_DIR/../../.." && pwd)}"
OUT_DIR="${1:-$HBOT_WS/eval/mrf_fclv_phase3}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-63}"

source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
source "$HBOT_WS/install/hbot_description/share/hbot_description/package.bash"
source "$HBOT_WS/install/hbot_simulation/share/hbot_simulation/package.bash"
source "$HBOT_WS/install/hbot_mrf_failure_detector/share/hbot_mrf_failure_detector/package.bash"

mkdir -p "$OUT_DIR"

GT_MAP="$HBOT_WS/src/hbot_mrf_failure_detector/maps/hbot_house_gt_map.yaml"
SLAM_MAP="$HBOT_WS/src/hbot_bringup/maps/hbot_house_sim.yaml"
WORLD_STATIC="$(ros2 pkg prefix hbot_simulation)/share/hbot_simulation/worlds/hbot_house.world"
WORLD_MOD="$HBOT_WS/src/hbot_mrf_failure_detector/worlds/hbot_house_clutter_moderate.world"

run_case() {
  local SC="$1"
  local WORLD="$2"
  local MAP="$3"
  local CSV="$OUT_DIR/${4}"
  local EVJSON="$OUT_DIR/${SC}_events.json"
  local GTOX="$5"
  local GTOY="$6"
  local LOG="/tmp/phase3_${SC}.log"

  echo "=========================================="
  echo "=== Running $SC (world=$(basename "$WORLD"), map=$(basename "$MAP")) ==="
  echo "=========================================="

  setsid ros2 launch hbot_mrf_failure_detector phase3_sim_amcl_mrf.launch.py \
    world:="$WORLD" map:="$MAP" headless:=true run_rviz:=false \
    > "$LOG" 2>&1 &
  local LAUNCH_PID=$!

  local LOG_PID=""
  cleanup_case() {
    if [ -n "$LOG_PID" ]; then
      kill -INT "$LOG_PID" 2>/dev/null || true
      sleep 1
    fi
    kill -TERM -- "-$LAUNCH_PID" 2>/dev/null || true
    sleep 3
  }
  trap cleanup_case RETURN

  # Wait until /map, /scan, /mrf/failure_prob or AMCL lifecycle is up
  local READY=0
  for i in $(seq 1 35); do
    if timeout 3 ros2 topic echo /ground_truth/odom --once >/dev/null 2>&1 && \
       timeout 3 ros2 topic echo /scan --once >/dev/null 2>&1 && \
       ros2 node list 2>/dev/null | grep -q "amcl" && \
       ros2 node list 2>/dev/null | grep -q "mrf_failure_detector_node"; then
      READY=1
      echo "Stack ready after check #$i"
      break
    fi
    sleep 1
  done
  if [ "$READY" -ne 1 ]; then
    echo "ERROR: $SC stack did not become ready." >&2
    tail -40 "$LOG" >&2
    return 1
  fi
  sleep 2

  python3 "$SCRIPT_DIR/online_phase3_logger.py" \
    --ros-args -p use_sim_time:=true -p out_csv:="$CSV" \
    -p gt_offset_x:="$GTOX" -p gt_offset_y:="$GTOY" \
    > "/tmp/phase3_${SC}_logger.log" 2>&1 &
  LOG_PID=$!
  sleep 1

  timeout 180 python3 "$SCRIPT_DIR/phase3_scenario_driver.py" \
    --scenario "$SC" --events-out "$EVJSON" \
    --ros-args -p use_sim_time:=true

  echo "Saved $CSV ($(wc -l < "$CSV") lines)"
  cleanup_case
  trap - RETURN
  sleep 2
}

run_case p3a "$WORLD_STATIC" "$GT_MAP" p3a_static_kidnap.csv 0.0 0.0
run_case p3b "$WORLD_MOD" "$GT_MAP" p3b_clutter_drift.csv 0.0 0.0
run_case p3c "$WORLD_STATIC" "$SLAM_MAP" p3c_slam_map.csv 1.0 4.5

echo "=== All Phase 3 online benchmarks finished ==="
ls -lh "$OUT_DIR"
