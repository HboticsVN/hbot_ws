#!/usr/bin/env bash
# ==============================================================================
# export_hbot_edu.sh — Đồng bộ mã nguồn giảng dạy từ `hbot_ws` sang `../hbot_edu`
#
# Mục tiêu:
#   - Chỉ xuất 6 package giảng dạy (hbot_bringup, hbot_description,
#     hbot_simulation, hbot_web, hbot_driver, ydlidar_x3) + Docker Pi + scripts.
#   - Loại trừ 100% mã nghiên cứu PhD/ICISN (`hbot_odometry_fusion`, `csm`,
#     `rf2o_laser_odometry`, `ros2_laser_scan_matcher`, `icisn_benchmark.world`).
#   - Giữ nguyên các file riêng của `hbot_edu` (README.md, SYLLABUS.md, BOM.md,
#     hbot_edu.sh, docker/edu/, docker-compose*.yaml, .git/).
#
# Cách dùng:
#   ./scripts/export_hbot_edu.sh [TARGET_DIR]
#   Mặc định TARGET_DIR = <parent>/hbot_edu (vd: ~/Code/04_Personal/hbot/hbot_edu)
# ==============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_WS="$(cd "$SCRIPT_DIR/.." && pwd)"
DEFAULT_TARGET="$(cd "$SRC_WS/.." && pwd)/hbot_edu"
TARGET_DIR="${1:-$DEFAULT_TARGET}"

EDU_PACKAGES=(
  "hbot_bringup"
  "hbot_description"
  "hbot_simulation"
  "hbot_web"
  "hbot_driver"
  "ydlidar_x3"
)

EXCLUDED_ITEMS=(
  ".git"
  ".gitmodules"
  "__pycache__"
  "*.pyc"
  "*.db"
  "icisn_benchmark.world"
  "hbot_odometry_fusion"
  "hbot_mrf_failure_detector"
  "csm"
  "rf2o_laser_odometry"
  "ros2_laser_scan_matcher"
  "lds_006_driver"
)

echo ">>> Nguồn hbot_ws : $SRC_WS"
echo ">>> Đích hbot_edu : $TARGET_DIR"

mkdir -p "$TARGET_DIR/src" "$TARGET_DIR/scripts" "$TARGET_DIR/docker/pi" "$TARGET_DIR/docs/reference" "$TARGET_DIR/maps"

RSYNC_EXCLUDES=()
for item in "${EXCLUDED_ITEMS[@]}"; do
  RSYNC_EXCLUDES+=(--exclude "$item")
done

for pkg in "${EDU_PACKAGES[@]}"; do
  if [ ! -d "$SRC_WS/src/$pkg" ]; then
    echo "[WARN] Không tìm thấy src/$pkg — bỏ qua." >&2
    continue
  fi
  echo "  + Sync src/$pkg"
  rsync -a --delete "${RSYNC_EXCLUDES[@]}" "$SRC_WS/src/$pkg/" "$TARGET_DIR/src/$pkg/"
done

rm -f "$TARGET_DIR/src/hbot_simulation/worlds/icisn_benchmark.world"

for f in build_packages.sh build_packages_pi.sh sync_to_pi.sh hbot_web.service; do
  if [ -f "$SRC_WS/$f" ]; then
    cp -a "$SRC_WS/$f" "$TARGET_DIR/$f"
  fi
done

for s in ros_env.sh bringup.sh web_bringup.sh dev_sim_smoke.sh dev_sim_mapping_smoke.sh dev_sim_nav_smoke.sh; do
  if [ -f "$SRC_WS/scripts/$s" ]; then
    cp -a "$SRC_WS/scripts/$s" "$TARGET_DIR/scripts/$s"
  fi
done

if [ -d "$SRC_WS/docker/pi" ]; then
  rsync -a --delete "${RSYNC_EXCLUDES[@]}" "$SRC_WS/docker/pi/" "$TARGET_DIR/docker/pi/"
fi

for doc in simulation_guide.md sim_mapping_localization_guide.md hbot_web_architecture.md map_saving_guide.md ydlidar_x3_lidar.md dev_guide.md; do
  if [ -f "$SRC_WS/docs/$doc" ]; then
    cp -a "$SRC_WS/docs/$doc" "$TARGET_DIR/docs/reference/$doc"
  fi
done

echo ""
echo ">>> Kiểm tra rò rỉ dữ liệu nghiên cứu (PhD/ICISN)..."
LEAKS=$(find "$TARGET_DIR" -path "$TARGET_DIR/.git" -prune -o \( -iname "*icisn*" -o -iname "*odometry_fusion*" -o -iname "*rf2o*" -o -iname "*scan_matcher*" -o -iname "*mrf*" \) -print || true)
if [ -n "$LEAKS" ]; then
  echo "[ERROR] Phát hiện file nghiên cứu bị lọt:" >&2
  echo "$LEAKS" >&2
  exit 1
fi
echo ">>> Sạch 100%! Đã đồng bộ sang $TARGET_DIR."
