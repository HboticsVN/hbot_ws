#!/bin/bash
set -e

workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$workspace_dir"

source /opt/ros/humble/setup.bash

mkdir -p build_pi_humble install_pi_humble log_pi_humble

echo "Building hbot_web (C++17) for Raspberry Pi ARM64 (ROS 2 Humble)..."
colcon --log-base log_pi_humble build \
  --build-base build_pi_humble \
  --install-base install_pi_humble \
  --packages-select hbot_web \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

if [ "$(id -u)" -eq 0 ]; then
  host_uid=$(stat -c '%u' "$workspace_dir/src")
  host_gid=$(stat -c '%g' "$workspace_dir/src")
  chown -R "$host_uid:$host_gid" build_pi_humble install_pi_humble log_pi_humble
fi

echo "Done! Artifacts ready at: $workspace_dir/install_pi_humble/hbot_web"
