#!/bin/bash
set -e

workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$workspace_dir"

PI_USER=${1:-root}
PI_HOST=${2:-hbot.local}
PI_DEST=${3:-/root/hbot_ws}

SRC_PKG="install_pi_humble/hbot_web"

if [ ! -d "$SRC_PKG" ]; then
  echo "Error: $SRC_PKG not found!"
  echo "Build it first with:"
  echo "  docker compose -f docker/pi-humble/docker-compose.yaml up --build"
  exit 1
fi

echo "==========================================="
echo "HBOT Web (ROS 2 Humble) Pi Sync Tool"
echo "==========================================="
echo "Source:      $SRC_PKG/"
echo "Destination: $PI_USER@$PI_HOST:$PI_DEST/install/hbot_web/"
echo "(Other Humble packages & scripts/ros_env.sh on Pi are untouched)"
echo "==========================================="

ssh -o ConnectTimeout=5 "$PI_USER@$PI_HOST" "mkdir -p \"$PI_DEST/install/hbot_web\""
rsync -avz --delete --progress "$SRC_PKG/" "$PI_USER@$PI_HOST:$PI_DEST/install/hbot_web/"

echo "==========================================="
echo "Sync completed! Restart the service on Pi:"
echo "  ssh $PI_USER@$PI_HOST 'systemctl restart hbot_web.service'"
echo "==========================================="
