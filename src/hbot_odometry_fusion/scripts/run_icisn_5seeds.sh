#!/usr/bin/env bash
# Full 5-seed ICISN 2027 simulation benchmark runner (with safe post-move rebuild & seed42 reuse).
#
# Usage:
#   bash src/hbot_odometry_fusion/scripts/run_icisn_5seeds.sh [s2|s1|both] [rate]
#
# Examples:
#   bash src/hbot_odometry_fusion/scripts/run_icisn_5seeds.sh s2 1.0      # ~66 min (reuses seed=42)
#   bash src/hbot_odometry_fusion/scripts/run_icisn_5seeds.sh both 1.0    # ~2.5 h (S2 + S1, 5 seeds each)

set -eo pipefail

TARGET="${1:-both}"
RATE="${2:-1.0}"
SEEDS="42,101,202,303,404"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HBOT_WS="$(cd "$SCRIPT_DIR/../../.." && pwd)"
BAG_DIR="$HBOT_WS/bags/icisn_sim_loop"
SEED42_DIR="$HBOT_WS/eval/icisn_s2_seed42"

export HBOT_WS
export SKIP_EXISTING="${SKIP_EXISTING:-true}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-49}"

if [ ! -d "$BAG_DIR" ]; then
  echo "ERROR: Bag directory not found: $BAG_DIR" >&2
  exit 1
fi

# 1. Clean-rebuild the 6 benchmark packages if workspace was moved or aggregate_seeds is missing
NEED_REBUILD="false"
if [ ! -e "$HBOT_WS/install/hbot_odometry_fusion/bin/aggregate_seeds" ]; then
  NEED_REBUILD="true"
fi
if [ -L "$HBOT_WS/install/hbot_odometry_fusion/share/hbot_odometry_fusion/package.xml" ] && \
   [ ! -e "$HBOT_WS/install/hbot_odometry_fusion/share/hbot_odometry_fusion/package.xml" ]; then
  NEED_REBUILD="true"
fi

if [ "$NEED_REBUILD" = "true" ]; then
  echo "=== Rebuilding benchmark packages at new workspace path: $HBOT_WS ==="
  source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
  PKGS=(hbot_description hbot_bringup hbot_simulation csm ros2_laser_scan_matcher hbot_odometry_fusion)
  cd "$HBOT_WS"
  for p in "${PKGS[@]}"; do
    rm -rf "$HBOT_WS/build/$p" "$HBOT_WS/install/$p"
  done
  colcon build --symlink-install \
    --packages-select "${PKGS[@]}" \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release
fi

source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
source "$HBOT_WS/install/setup.bash"

run_s2() {
  local OUT_S2="$HBOT_WS/eval/icisn_s2_5seeds"
  mkdir -p "$OUT_S2"
  # Reuse already-verified seed=42 runs from eval/icisn_s2_seed42 if present
  if [ -d "$SEED42_DIR" ]; then
    for d in "$SEED42_DIR"/*_seed42; do
      [ -d "$d" ] || continue
      local base
      base="$(basename "$d")"
      if [ ! -s "$OUT_S2/$base/metrics.json" ]; then
        echo "Reusing existing $base -> $OUT_S2/$base"
        cp -r "$d" "$OUT_S2/$base"
      fi
    done
  fi

  echo "=== [S2: s2_spatial_slip] Running 5 seeds ($SEEDS) at rate=$RATE ==="
  bash "$SCRIPT_DIR/run_fusion_benchmark.sh" \
    "$BAG_DIR" "$OUT_S2" s2_spatial_slip "$SEEDS" false "$RATE" scan_matcher

  echo "=== [S2: s2_spatial_slip] Aggregating 5-seed Mean ± Std ==="
  ros2 run hbot_odometry_fusion aggregate_seeds "$OUT_S2" \
    --seeds "$SEEDS" \
    --json-out "$OUT_S2/summary_5seeds.json" \
    --md-out "$OUT_S2/summary_5seeds.md"
}

run_s1() {
  local OUT_S1="$HBOT_WS/eval/icisn_s1_5seeds"
  mkdir -p "$OUT_S1"
  # c0_clean and c_laser_only are independent of wheel noise profile; reuse from seed42
  for det in c0_clean_seed42 c_laser_only_seed42; do
    if [ -s "$SEED42_DIR/$det/metrics.json" ] && [ ! -s "$OUT_S1/$det/metrics.json" ]; then
      echo "Reusing deterministic baseline $det -> $OUT_S1/$det"
      cp -r "$SEED42_DIR/$det" "$OUT_S1/$det"
    fi
  done

  echo "=== [S1: s1_moderate] Running 5 seeds ($SEEDS) at rate=$RATE ==="
  bash "$SCRIPT_DIR/run_fusion_benchmark.sh" \
    "$BAG_DIR" "$OUT_S1" s1_moderate "$SEEDS" false "$RATE" scan_matcher

  echo "=== [S1: s1_moderate] Aggregating 5-seed Mean ± Std ==="
  ros2 run hbot_odometry_fusion aggregate_seeds "$OUT_S1" \
    --seeds "$SEEDS" \
    --json-out "$OUT_S1/summary_5seeds.json" \
    --md-out "$OUT_S1/summary_5seeds.md"
}

case "$TARGET" in
  s2)
    run_s2
    ;;
  s1)
    run_s1
    ;;
  both)
    run_s2
    run_s1
    ;;
  *)
    echo "Usage: $0 [s2|s1|both] [rate]" >&2
    exit 1
    ;;
esac

echo "=== All requested 5-seed benchmarks complete! ==="
