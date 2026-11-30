#pragma once

#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>

namespace hbot_web {

struct SystemMetricsSnapshot {
  double cpu_percent{0.0};
  double ram_percent{0.0};
  double ram_used_mb{0.0};
  double ram_total_mb{0.0};
  double disk_percent{0.0};
  double cpu_temp_c{-1.0};
  double tx_kbps{0.0};
  double rx_kbps{0.0};
  std::string ip_address{"127.0.0.1"};
};

// Reads Raspberry Pi / Linux system metrics directly from /proc, /sys, statvfs,
// and getifaddrs — zero subprocess overhead.
class SysMetrics {
public:
  SysMetrics();

  SystemMetricsSnapshot sample();

private:
  double sampleCpuPercent();
  void sampleMemory(double & percent, double & used_mb, double & total_mb);
  double sampleDiskPercent();
  double sampleCpuTempC();
  void sampleNetworkThroughput(double & tx_kbps, double & rx_kbps);
  std::string samplePrimaryIp();

  std::mutex mutex_;
  uint64_t prev_cpu_total_{0};
  uint64_t prev_cpu_idle_{0};
  bool has_prev_cpu_{false};

  uint64_t prev_rx_bytes_{0};
  uint64_t prev_tx_bytes_{0};
  std::chrono::steady_clock::time_point prev_net_time_{};
  bool has_prev_net_{false};
};

}  // namespace hbot_web
