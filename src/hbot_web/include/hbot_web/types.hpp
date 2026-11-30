#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace hbot_web {

using ClientId = uint64_t;

// Subscription channels bitmask — clients only receive data relevant to their active page.
enum Channel : uint32_t {
  CH_NONE        = 0,
  CH_BASIC       = 1u << 0,  // battery, odom_vel, estop, mode_status
  CH_TELEOP      = 1u << 1,  // teleop_status, lease notifications
  CH_MAP         = 1u << 2,  // binary /map, binary /scan, map_pose, plan
  CH_DIAGNOSTICS = 1u << 3,  // lightweight 2Hz health & Hz (burst generic probes)
  CH_SCAN_BIN    = 1u << 4,  // binary /scan only (used by /diagnostics live radar)
  CH_WIFI        = 1u << 5,  // wifi status/scan/saved updates
  CH_SYSTEM      = 1u << 6,  // 1Hz system metrics (CPU, RAM, Temp, IP, WiFi summary)
  CH_DIAG_LIVE   = 1u << 7,  // full live /imu + /scan + /odom_wheel + /cmd_vel details
};

inline uint32_t parseChannelName(const std::string & name) {
  if (name == "basic") return CH_BASIC;
  if (name == "teleop") return CH_TELEOP;
  if (name == "map") return CH_MAP;
  if (name == "diagnostics") return CH_DIAGNOSTICS;
  if (name == "diag_live") return CH_DIAG_LIVE;
  if (name == "scan_bin") return CH_SCAN_BIN;
  if (name == "wifi") return CH_WIFI;
  if (name == "system") return CH_SYSTEM;
  return CH_NONE;
}

// Binary frame magic bytes (Little-Endian)
constexpr uint8_t BIN_MAGIC_MAP  = 0x01;
constexpr uint8_t BIN_MAGIC_SCAN = 0x02;

struct MapFrameHeader {
  uint8_t magic{BIN_MAGIC_MAP};
  uint8_t reserved[3]{0, 0, 0};
  uint32_t width{0};
  uint32_t height{0};
  float resolution{0.05f};
  float origin_x{0.0f};
  float origin_y{0.0f};
  float origin_yaw{0.0f};
};
static_assert(sizeof(MapFrameHeader) == 28, "MapFrameHeader must be 28 bytes");

struct ScanFrameHeader {
  uint8_t magic{BIN_MAGIC_SCAN};
  uint8_t reserved[3]{0, 0, 0};
  float angle_min{0.0f};
  float angle_increment{0.0f};
  float range_min{0.0f};
  float range_max{0.0f};
  uint32_t count{0};
};
static_assert(sizeof(ScanFrameHeader) == 24, "ScanFrameHeader must be 24 bytes");

inline std::vector<uint8_t> buildMapBinaryFrame(
  uint32_t width, uint32_t height, float resolution,
  float origin_x, float origin_y, float origin_yaw,
  const std::vector<int8_t> & cells)
{
  MapFrameHeader hdr;
  hdr.width = width;
  hdr.height = height;
  hdr.resolution = resolution;
  hdr.origin_x = origin_x;
  hdr.origin_y = origin_y;
  hdr.origin_yaw = origin_yaw;

  std::vector<uint8_t> out(sizeof(MapFrameHeader) + cells.size());
  std::memcpy(out.data(), &hdr, sizeof(MapFrameHeader));
  if (!cells.empty()) {
    std::memcpy(out.data() + sizeof(MapFrameHeader), cells.data(), cells.size());
  }
  return out;
}

inline std::vector<uint8_t> buildScanBinaryFrame(
  float angle_min, float angle_increment,
  float range_min, float range_max,
  const std::vector<float> & ranges)
{
  ScanFrameHeader hdr;
  hdr.angle_min = angle_min;
  hdr.angle_increment = angle_increment;
  hdr.range_min = range_min;
  hdr.range_max = range_max;
  hdr.count = static_cast<uint32_t>(ranges.size());

  std::vector<uint8_t> out(sizeof(ScanFrameHeader) + ranges.size() * sizeof(float));
  std::memcpy(out.data(), &hdr, sizeof(ScanFrameHeader));
  if (!ranges.empty()) {
    float * dst = reinterpret_cast<float *>(out.data() + sizeof(ScanFrameHeader));
    for (size_t i = 0; i < ranges.size(); ++i) {
      float r = ranges[i];
      dst[i] = (std::isfinite(r) && r >= range_min && r <= range_max) ? r : 0.0f;
    }
  }
  return out;
}

struct TwistCmd {
  double linear_x{0.0};
  double angular_z{0.0};
};

}  // namespace hbot_web
