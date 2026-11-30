# HBOT Web Cross-Compile Container (Raspberry Pi ARM64 — ROS 2 Humble)

Dedicated, lightweight ARM64 cross-compile container using `ros:humble-ros-base` (Ubuntu 22.04) so you can build and deploy the new C++ `hbot_web` package directly onto a Raspberry Pi still running **ROS 2 Humble**, without interfering with `install_pi/` (ROS 2 Jazzy) or overwriting other Humble packages on the robot.

## 0. Register QEMU ARM64 Emulation (once after host reboot)

```bash
docker run --privileged --rm tonistiigi/binfmt --install arm64
```

## 1. Build `hbot_web` for ARM64 Humble

```bash
docker compose -f docker/pi-humble/docker-compose.yaml up --build
```

Outputs are written to `build_pi_humble/`, `install_pi_humble/`, and `log_pi_humble/` (all git-ignored).

## 2. Deploy only `hbot_web` to the Raspberry Pi

```bash
./docker/pi-humble/sync_web_humble.sh [PI_USER] [PI_HOST] [PI_DEST]
# Defaults: root hbot.local /root/hbot_ws
```

This syncs **only** `install_pi_humble/hbot_web/` → `/root/hbot_ws/install/hbot_web/`, keeping all existing Humble packages (`hbot_driver`, `hbot_bringup`, ...) and `scripts/ros_env.sh` on the Pi intact.

Then restart the dashboard service on the Pi:
```bash
ssh root@hbot.local "systemctl restart hbot_web.service"
```
