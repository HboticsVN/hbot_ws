#include "hbot_web/sys_metrics.hpp"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <sys/statvfs.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

namespace hbot_web {

SysMetrics::SysMetrics()
{
  // Prime CPU and network counters
  sample();
}

SystemMetricsSnapshot SysMetrics::sample()
{
  std::lock_guard<std::mutex> lock(mutex_);
  SystemMetricsSnapshot s;
  s.cpu_percent = sampleCpuPercent();
  sampleMemory(s.ram_percent, s.ram_used_mb, s.ram_total_mb);
  s.disk_percent = sampleDiskPercent();
  s.cpu_temp_c = sampleCpuTempC();
  sampleNetworkThroughput(s.tx_kbps, s.rx_kbps);
  s.ip_address = samplePrimaryIp();
  return s;
}

double SysMetrics::sampleCpuPercent()
{
  std::ifstream ifs("/proc/stat");
  if (!ifs.is_open()) {
    return 0.0;
  }
  std::string label;
  uint64_t user = 0, nice = 0, system = 0, idle = 0, iowait = 0, irq = 0, softirq = 0, steal = 0;
  ifs >> label >> user >> nice >> system >> idle >> iowait >> irq >> softirq >> steal;
  if (label != "cpu") {
    return 0.0;
  }

  const uint64_t idle_all = idle + iowait;
  const uint64_t total = user + nice + system + idle_all + irq + softirq + steal;

  double pct = 0.0;
  if (has_prev_cpu_ && total > prev_cpu_total_) {
    const uint64_t total_diff = total - prev_cpu_total_;
    const uint64_t idle_diff = (idle_all >= prev_cpu_idle_) ? (idle_all - prev_cpu_idle_) : 0;
    pct = 100.0 * static_cast<double>(total_diff - idle_diff) / static_cast<double>(total_diff);
    pct = std::clamp(pct, 0.0, 100.0);
  }

  prev_cpu_total_ = total;
  prev_cpu_idle_ = idle_all;
  has_prev_cpu_ = true;
  return std::round(pct * 10.0) / 10.0;
}

void SysMetrics::sampleMemory(double & percent, double & used_mb, double & total_mb)
{
  std::ifstream ifs("/proc/meminfo");
  if (!ifs.is_open()) {
    percent = 0.0;
    used_mb = 0.0;
    total_mb = 0.0;
    return;
  }
  uint64_t mem_total_kb = 0;
  uint64_t mem_avail_kb = 0;
  std::string key;
  uint64_t val = 0;
  std::string unit;
  while (ifs >> key >> val) {
    std::getline(ifs, unit);
    if (key == "MemTotal:") {
      mem_total_kb = val;
    } else if (key == "MemAvailable:") {
      mem_avail_kb = val;
    }
    if (mem_total_kb > 0 && mem_avail_kb > 0) {
      break;
    }
  }
  if (mem_total_kb == 0) {
    percent = 0.0;
    return;
  }
  const uint64_t used_kb = (mem_total_kb >= mem_avail_kb) ? (mem_total_kb - mem_avail_kb) : 0;
  total_mb = static_cast<double>(mem_total_kb) / 1024.0;
  used_mb = static_cast<double>(used_kb) / 1024.0;
  percent = std::round((100.0 * static_cast<double>(used_kb) / static_cast<double>(mem_total_kb)) * 10.0) / 10.0;
}

double SysMetrics::sampleDiskPercent()
{
  struct statvfs st{};
  if (statvfs("/", &st) != 0 || st.f_blocks == 0) {
    return 0.0;
  }
  const double total = static_cast<double>(st.f_blocks);
  const double free_b = static_cast<double>(st.f_bavail);
  const double used = std::max(0.0, total - free_b);
  return std::round((100.0 * used / total) * 10.0) / 10.0;
}

double SysMetrics::sampleCpuTempC()
{
  // Works on Raspberry Pi and most Linux x86/ARM boards
  static const char * kThermalPaths[] = {
    "/sys/class/thermal/thermal_zone0/temp",
    "/sys/class/hwmon/hwmon0/temp1_input"
  };
  for (const char * p : kThermalPaths) {
    std::ifstream ifs(p);
    if (ifs.is_open()) {
      double millic = 0.0;
      if (ifs >> millic && millic > 0.0) {
        return std::round((millic / 1000.0) * 10.0) / 10.0;
      }
    }
  }
  return -1.0;
}

void SysMetrics::sampleNetworkThroughput(double & tx_kbps, double & rx_kbps)
{
  tx_kbps = 0.0;
  rx_kbps = 0.0;

  std::ifstream ifs("/proc/net/dev");
  if (!ifs.is_open()) {
    return;
  }
  std::string line;
  std::getline(ifs, line);
  std::getline(ifs, line);

  uint64_t rx_total = 0;
  uint64_t tx_total = 0;
  while (std::getline(ifs, line)) {
    auto colon = line.find(':');
    if (colon == std::string::npos) {
      continue;
    }
    std::string iface = line.substr(0, colon);
    iface.erase(0, iface.find_first_not_of(" \t"));
    if (iface == "lo") {
      continue;
    }
    std::istringstream iss(line.substr(colon + 1));
    uint64_t rx_bytes = 0, dummy = 0, tx_bytes = 0;
    iss >> rx_bytes >> dummy >> dummy >> dummy >> dummy >> dummy >> dummy >> dummy >> tx_bytes;
    rx_total += rx_bytes;
    tx_total += tx_bytes;
  }

  auto now = std::chrono::steady_clock::now();
  if (has_prev_net_) {
    double dt = std::chrono::duration<double>(now - prev_net_time_).count();
    if (dt > 0.05) {
      const double rx_diff = (rx_total >= prev_rx_bytes_) ? static_cast<double>(rx_total - prev_rx_bytes_) : 0.0;
      const double tx_diff = (tx_total >= prev_tx_bytes_) ? static_cast<double>(tx_total - prev_tx_bytes_) : 0.0;
      rx_kbps = std::round(((rx_diff / dt) / 1024.0) * 10.0) / 10.0;
      tx_kbps = std::round(((tx_diff / dt) / 1024.0) * 10.0) / 10.0;
    }
  }
  prev_rx_bytes_ = rx_total;
  prev_tx_bytes_ = tx_total;
  prev_net_time_ = now;
  has_prev_net_ = true;
}

std::string SysMetrics::samplePrimaryIp()
{
  struct ifaddrs * ifaddr = nullptr;
  if (getifaddrs(&ifaddr) == -1) {
    return "127.0.0.1";
  }

  std::string preferred_wifi;
  std::string fallback_ip;

  for (struct ifaddrs * ifa = ifaddr; ifa != nullptr; ifa = ifa->ifa_next) {
    if (!ifa->ifa_addr || ifa->ifa_addr->sa_family != AF_INET) {
      continue;
    }
    if ((ifa->ifa_flags & IFF_LOOPBACK) || !(ifa->ifa_flags & IFF_UP)) {
      continue;
    }
    char buf[INET_ADDRSTRLEN]{};
    auto * sin = reinterpret_cast<struct sockaddr_in *>(ifa->ifa_addr);
    if (!inet_ntop(AF_INET, &sin->sin_addr, buf, sizeof(buf))) {
      continue;
    }
    std::string name(ifa->ifa_name ? ifa->ifa_name : "");
    if (name.rfind("wl", 0) == 0 && preferred_wifi.empty()) {
      preferred_wifi = buf;
    } else if (fallback_ip.empty() && name.rfind("docker", 0) != 0 && name.rfind("br-", 0) != 0) {
      fallback_ip = buf;
    }
  }

  freeifaddrs(ifaddr);
  if (!preferred_wifi.empty()) {
    return preferred_wifi;
  }
  if (!fallback_ip.empty()) {
    return fallback_ip;
  }
  return "127.0.0.1";
}

}  // namespace hbot_web
