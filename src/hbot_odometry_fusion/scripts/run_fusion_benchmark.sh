#!/usr/bin/env bash
# Batch replay runner for HBOT multi-source odometry fusion experiments (ICISN 2027).
#
# Usage:
#   ./run_fusion_benchmark.sh <bag_dir> <out_root> [noise_profile] [seeds_csv] [real_robot] [rate]
#
# Examples:
#   # Simulation (S2 slip, 1 seed)
#   ./run_fusion_benchmark.sh /tmp/hbot_smoke_bag /tmp/eval_s2 s2_slip "42" false 1.0
#   # Simulation (S2 slip, 5 seeds)
#   ./run_fusion_benchmark.sh ~/bags/sim_loop ~/eval/sim_s2 s2_slip "42,101,202,303,404" false 1.0
#   # Real HBOT rosbag replay (rate=1.0, C1-C4)
#   ./run_fusion_benchmark.sh ~/bags/real_r1 ~/eval/real_r1 none "0" true 1.0

set -eo pipefail

BAG_DIR="${1:?Usage: $0 <bag_dir> <out_root> [noise_profile] [seeds_csv] [real_robot] [rate]}"
OUT_ROOT="${2:?Usage: $0 <bag_dir> <out_root> [noise_profile] [seeds_csv] [real_robot] [rate]}"
NOISE_PROFILE="${3:-s2_slip}"
SEEDS_CSV="${4:-42}"
REAL_ROBOT="${5:-false}"
RATE="${6:-1.0}"
LASER_MATCHER="${7:-scan_matcher}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HBOT_WS="${HBOT_WS:-$(cd "$SCRIPT_DIR/../../.." && pwd)}"
SKIP_EXISTING="${SKIP_EXISTING:-true}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-49}"

source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
source "$HBOT_WS/install/setup.bash"

mkdir -p "$OUT_ROOT"

if [ "$REAL_ROBOT" = "true" ]; then
  MODES=(c1_wheel c_laser_only c2_wheel_imu c3_wheel_laser c4_full c5_adaptive)
  WHEEL_TOPIC="/odom_wheel_raw"
  # Auto-detect whether the bag recorded wheel odometry on /odom_wheel or /odom
  if [ -f "$BAG_DIR/metadata.yaml" ] && grep -q "name: /odom_wheel$" "$BAG_DIR/metadata.yaml"; then
    BAG_PLAY_ARGS=(--clock --rate "$RATE" --remap /odom_wheel:=/odom_wheel_raw /odom:=/odom_bag_ignored /imu:=/imu_raw /tf:=/tf_bag_ignored)
  else
    BAG_PLAY_ARGS=(--clock --rate "$RATE" --remap /odom:=/odom_wheel_raw /imu:=/imu_raw /tf:=/tf_bag_ignored)
  fi
else
  MODES=(c0_clean c_laser_only c1_wheel c2_wheel_imu c3_wheel_laser c4_full c5_adaptive)
  WHEEL_TOPIC="/ground_truth/odom"
  # Simulation bags already contain Gazebo's /clock matching sensor header stamps;
  # do NOT pass --clock (which would inject wall-clock recording timestamps onto /clock).
  BAG_PLAY_ARGS=(--rate "$RATE" --remap /odom:=/odom_bag_raw /tf:=/tf_bag_ignored)
fi

IFS=',' read -r -a SEEDS <<< "$SEEDS_CSV"

for SEED in "${SEEDS[@]}"; do
  for MODE in "${MODES[@]}"; do
    # Deterministic modes (c0_clean, c_laser_only) do not depend on wheel noise seed; run once
    if { [ "$MODE" = "c0_clean" ] || [ "$MODE" = "c_laser_only" ]; } && [ "$SEED" != "${SEEDS[0]}" ]; then
      continue
    fi
    RUN_DIR="$OUT_ROOT/${MODE}_seed${SEED}"
    if [ "$SKIP_EXISTING" = "true" ] && [ -s "$RUN_DIR/metrics.json" ]; then
      echo "=== Skipping existing completed run: mode=$MODE seed=$SEED ($RUN_DIR/metrics.json) ==="
      continue
    fi
    mkdir -p "$RUN_DIR"
    echo "=== Running mode=$MODE profile=$NOISE_PROFILE seed=$SEED real=$REAL_ROBOT rate=$RATE ==="

    setsid ros2 launch hbot_odometry_fusion fusion_experiment.launch.py \
      mode:="$MODE" \
      noise_profile:="$NOISE_PROFILE" \
      laser_matcher:="$LASER_MATCHER" \
      seed:="$SEED" \
      use_sim_time:=true \
      real_robot:="$REAL_ROBOT" \
      run_cartographer:=true \
      wheel_input_topic:="$WHEEL_TOPIC" \
      output_dir:="$RUN_DIR" \
      > "$RUN_DIR/launch.log" 2>&1 &
    LPID=$!

    sleep 3
    ros2 bag play "$BAG_DIR" "${BAG_PLAY_ARGS[@]}" \
      > "$RUN_DIR/play.log" 2>&1
    sleep 2

    # Cleanly terminate the entire launch process group (flushes trajectory_logger TUM files)
    kill -INT -- "-$LPID" 2>/dev/null || true
    sleep 2
    kill -TERM -- "-$LPID" 2>/dev/null || true
    wait "$LPID" 2>/dev/null || true
    sleep 1

    echo "--- Metrics [$MODE, seed=$SEED] ---"
    ros2 run hbot_odometry_fusion evaluate_fusion "$RUN_DIR" --json-out "$RUN_DIR/metrics.json"
  done
done

echo "=== Benchmark complete! Results in $OUT_ROOT ==="
