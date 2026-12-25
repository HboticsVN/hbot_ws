#!/usr/bin/env bash
# Automated headless online benchmark: Gazebo Sim 8 + Cartographer Pure Localization + MRF-FCLV.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HBOT_WS="${HBOT_WS:-$(cd "$SCRIPT_DIR/../../.." && pwd)}"
OUT_DIR="${1:-$HBOT_WS/eval/mrf_fclv_carto}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-71}"

source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
source "$HBOT_WS/install/hbot_description/share/hbot_description/package.bash"
source "$HBOT_WS/install/hbot_simulation/share/hbot_simulation/package.bash"
source "$HBOT_WS/install/hbot_mrf_failure_detector/share/hbot_mrf_failure_detector/package.bash"

mkdir -p "$OUT_DIR"

PBSTREAM="$HBOT_WS/src/hbot_mrf_failure_detector/maps/hbot_house.pbstream"
WORLD_STATIC="$(ros2 pkg prefix hbot_simulation)/share/hbot_simulation/worlds/hbot_house.world"
WORLD_MOD="$HBOT_WS/src/hbot_mrf_failure_detector/worlds/hbot_house_clutter_moderate.world"

if [ ! -f "$PBSTREAM" ]; then
  echo "ERROR: Missing pbstream map: $PBSTREAM" >&2
  exit 1
fi

run_case() {
  local SC="$1"
  local WORLD="$2"
  local CSV="$OUT_DIR/${3}"
  local EVJSON="$OUT_DIR/${SC}_events.json"
  local LOG="/tmp/carto_${SC}.log"

  echo "=========================================="
  echo "=== Running $SC (world=$(basename "$WORLD"), pbstream=$(basename "$PBSTREAM")) ==="
  echo "=========================================="

  setsid ros2 launch hbot_mrf_failure_detector mrf_cartographer_localize.launch.py \
    start_sim:=true use_sim_time:=true headless:=true run_rviz:=false \
    world:="$WORLD" pbstream:="$PBSTREAM" \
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

  local READY=0
  for i in $(seq 1 40); do
    if timeout 3 ros2 topic echo /ground_truth/odom --once >/dev/null 2>&1 && \
       timeout 3 ros2 topic echo /scan --once >/dev/null 2>&1 && \
       timeout 3 ros2 topic echo /mrf/reliability --once >/dev/null 2>&1 && \
       ros2 node list 2>/dev/null | grep -q "cartographer_node" && \
       ros2 node list 2>/dev/null | grep -q "mrf_failure_detector_node"; then
      READY=1
      echo "Stack ready after check #$i"
      break
    fi
    sleep 1
  done
  if [ "$READY" -ne 1 ]; then
    echo "ERROR: $SC stack did not become ready." >&2
    tail -50 "$LOG" >&2
    return 1
  fi
  sleep 2

  python3 "$SCRIPT_DIR/online_phase3_logger.py" \
    --ros-args -p use_sim_time:=true -p out_csv:="$CSV" \
    -p gt_offset_x:=1.0 -p gt_offset_y:=4.5 \
    > "/tmp/carto_${SC}_logger.log" 2>&1 &
  LOG_PID=$!
  sleep 1

  timeout 220 python3 "$SCRIPT_DIR/carto_online_driver.py" \
    --scenario "$SC" --events-out "$EVJSON" \
    --ros-args -p use_sim_time:=true

  echo "Saved $CSV ($(wc -l < "$CSV") lines)"
  cleanup_case
  trap - RETURN
  sleep 2
}

run_case c1 "$WORLD_STATIC" c1_static_kidnap.csv
run_case c2 "$WORLD_MOD" c2_clutter_drift.csv

echo "=== All Cartographer Pure Localization online benchmarks finished ==="
ls -lh "$OUT_DIR"
