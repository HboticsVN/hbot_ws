#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nlohmann/json.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "hbot_web/sys_metrics.hpp"
#include "hbot_web/teleop_watchdog.hpp"
#include "hbot_web/wifi_manager.hpp"

namespace hbot_web {

// Zero-allocation fixed-size rate estimator (handles up to 256+ Hz without heap churn).
struct RateWindow {
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  static constexpr size_t kCap = 512;
  std::array<TimePoint, kCap> ring{};
  size_t head{0};
  size_t count{0};
  TimePoint last_stamp{};
  bool has_data{false};

  void record(TimePoint now = Clock::now())
  {
    has_data = true;
    last_stamp = now;
    ring[head] = now;
    head = (head + 1) % kCap;
    if (count < kCap) {
      ++count;
    }
  }

  double hz(TimePoint now = Clock::now()) const
  {
    if (!has_data || count < 2) {
      return 0.0;
    }
    const auto cutoff = now - std::chrono::seconds(2);
    size_t valid = 0;
    TimePoint oldest{};
    TimePoint newest{};
    for (size_t i = 0; i < count; ++i) {
      const size_t idx = (head + kCap - 1 - i) % kCap;
      const auto t = ring[idx];
      if (t < cutoff) {
        break;
      }
      if (valid == 0) newest = t;
      oldest = t;
      ++valid;
    }
    if (valid < 2) {
      return (valid == 1) ? 0.5 : 0.0;
    }
    const double span = std::chrono::duration<double>(newest - oldest).count();
    return (span > 1e-4) ? (static_cast<double>(valid - 1) / span) : 0.0;
  }

  int64_t ageMs(TimePoint now = Clock::now()) const
  {
    if (!has_data) return -1;
    return std::chrono::duration_cast<std::chrono::milliseconds>(now - last_stamp).count();
  }

  std::string statusStr(int64_t stale_ms, TimePoint now = Clock::now()) const
  {
    if (!has_data) return "missing";
    return (ageMs(now) <= stale_ms) ? "ok" : "stale";
  }
};

struct TfLinkStatus {
  std::string parent_frame;
  std::string child_frame;
  bool ok{false};
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double yaw_deg{0.0};
  std::string error;
};

// Aggregates real-time rates, ages, and latest sensor values in C++ with minimal
// per-callback CPU cost. Supports both:
// - Lite mode: burst GenericSubscription probes (0 deserialization, ~20% duty cycle)
// - Live mode: full sensor values + radar when user explicitly enables Live Details
class DiagnosticsTracker {
public:
  void onScan(const sensor_msgs::msg::LaserScan & msg);
  void onImu(const sensor_msgs::msg::Imu & msg);
  void onOdom(const nav_msgs::msg::Odometry & msg, bool is_wheel_odom);
  void onBatteryVoltage(float voltage);
  void onBatteryPercent(float percent);
  void onCmdVel(const std::string & channel, const geometry_msgs::msg::Twist & msg);
  void updateTfLinks(std::vector<TfLinkStatus> links);

  // Record burst probe result for a topic (measured over a short window in Lite mode)
  void recordProbeResult(const std::string & key, double measured_hz, bool received_any);

  nlohmann::json buildSnapshotJson(
    const TeleopStatusSnapshot & teleop,
    const SystemMetricsSnapshot & sys,
    const WifiStatus & wifi,
    size_t ws_clients,
    const std::string & workflow_mode,
    const std::string & active_map,
    bool live_mode);

private:
  struct ProbeCache {
    bool valid{false};
    bool ok{false};
    double hz{0.0};
    RateWindow::TimePoint updated_at{};
  };
  struct ScanStats {
    RateWindow rate;
    std::string frame_id;
    size_t total_rays{0};
    size_t valid_rays{0};
    float min_range{0.0f};
    float max_range{0.0f};
    float range_min_cfg{0.0f};
    float range_max_cfg{0.0f};
    float angle_min_deg{0.0f};
    float angle_max_deg{0.0f};
  };

  struct ImuStats {
    RateWindow rate;
    std::string frame_id;
    double qx{0.0}, qy{0.0}, qz{0.0}, qw{1.0};
    double gx{0.0}, gy{0.0}, gz{0.0};
    double ax{0.0}, ay{0.0}, az{0.0};
  };

  struct OdomStats {
    RateWindow rate;
    std::string frame_id;
    std::string child_frame_id;
    double x{0.0}, y{0.0}, yaw_rad{0.0};
    double vx{0.0}, wz{0.0};
    double total_distance{0.0};
    double prev_x{0.0}, prev_y{0.0};
    bool has_prev_pos{false};
  };

  struct CmdStats {
    RateWindow rate;
    double linear_x{0.0};
    double angular_z{0.0};
  };

  std::mutex mutex_;
  ScanStats scan_;
  ImuStats imu_;
  OdomStats odom_;
  OdomStats odom_wheel_;
  RateWindow battery_rate_;
  double battery_voltage_{0.0};
  double battery_percent_{0.0};
  CmdStats cmd_teleop_;
  CmdStats cmd_nav_;
  CmdStats cmd_final_;
  std::vector<TfLinkStatus> tf_links_;

  ProbeCache probe_scan_;
  ProbeCache probe_imu_;
  ProbeCache probe_odom_wheel_;
  ProbeCache probe_cmd_teleop_;
  ProbeCache probe_cmd_nav_;
  ProbeCache probe_cmd_final_;
};

}  // namespace hbot_web
