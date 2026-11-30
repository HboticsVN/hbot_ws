#include "hbot_web/diagnostics_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace hbot_web {

namespace {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

double roundN(double v, int decimals)
{
  if (!std::isfinite(v)) return 0.0;
  double p = std::pow(10.0, decimals);
  return std::round(v * p) / p;
}

}  // namespace

void DiagnosticsTracker::onScan(const sensor_msgs::msg::LaserScan & msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  scan_.rate.record();
  scan_.frame_id = msg.header.frame_id;
  scan_.total_rays = msg.ranges.size();
  scan_.range_min_cfg = msg.range_min;
  scan_.range_max_cfg = msg.range_max;
  scan_.angle_min_deg = static_cast<float>(msg.angle_min * kRadToDeg);
  scan_.angle_max_deg = static_cast<float>(msg.angle_max * kRadToDeg);

  size_t valid = 0;
  float min_r = std::numeric_limits<float>::infinity();
  float max_r = 0.0f;
  for (float r : msg.ranges) {
    if (std::isfinite(r) && r >= msg.range_min && r <= msg.range_max) {
      ++valid;
      if (r < min_r) min_r = r;
      if (r > max_r) max_r = r;
    }
  }
  scan_.valid_rays = valid;
  scan_.min_range = std::isfinite(min_r) ? min_r : 0.0f;
  scan_.max_range = max_r;
}

void DiagnosticsTracker::onImu(const sensor_msgs::msg::Imu & msg)
{
  // Keep 200Hz callback ultra-lightweight: copy raw values only; compute Euler at 5Hz snapshot time
  std::lock_guard<std::mutex> lock(mutex_);
  imu_.rate.record();
  if (imu_.frame_id != msg.header.frame_id) {
    imu_.frame_id = msg.header.frame_id;
  }
  imu_.qx = msg.orientation.x;
  imu_.qy = msg.orientation.y;
  imu_.qz = msg.orientation.z;
  imu_.qw = msg.orientation.w;
  imu_.gx = msg.angular_velocity.x;
  imu_.gy = msg.angular_velocity.y;
  imu_.gz = msg.angular_velocity.z;
  imu_.ax = msg.linear_acceleration.x;
  imu_.ay = msg.linear_acceleration.y;
  imu_.az = msg.linear_acceleration.z;
}

void DiagnosticsTracker::onOdom(const nav_msgs::msg::Odometry & msg, bool is_wheel_odom)
{
  std::lock_guard<std::mutex> lock(mutex_);
  OdomStats & o = is_wheel_odom ? odom_wheel_ : odom_;
  o.rate.record();
  if (o.frame_id != msg.header.frame_id) o.frame_id = msg.header.frame_id;
  if (o.child_frame_id != msg.child_frame_id) o.child_frame_id = msg.child_frame_id;

  const double x = msg.pose.pose.position.x;
  const double y = msg.pose.pose.position.y;
  if (o.has_prev_pos) {
    const double step = std::hypot(x - o.prev_x, y - o.prev_y);
    if (std::isfinite(step) && step < 2.0) {
      o.total_distance += step;
    }
  }
  o.prev_x = x;
  o.prev_y = y;
  o.has_prev_pos = true;

  const double qx = msg.pose.pose.orientation.x;
  const double qy = msg.pose.pose.orientation.y;
  const double qz = msg.pose.pose.orientation.z;
  const double qw = msg.pose.pose.orientation.w;
  o.yaw_rad = std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));

  o.x = x;
  o.y = y;
  o.vx = msg.twist.twist.linear.x;
  o.wz = msg.twist.twist.angular.z;
}

void DiagnosticsTracker::onBatteryVoltage(float voltage)
{
  std::lock_guard<std::mutex> lock(mutex_);
  battery_rate_.record();
  battery_voltage_ = voltage;
}

void DiagnosticsTracker::onBatteryPercent(float percent)
{
  std::lock_guard<std::mutex> lock(mutex_);
  battery_rate_.record();
  battery_percent_ = percent;
}

void DiagnosticsTracker::onCmdVel(const std::string & channel, const geometry_msgs::msg::Twist & msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  CmdStats * target = nullptr;
  if (channel == "teleop") target = &cmd_teleop_;
  else if (channel == "nav") target = &cmd_nav_;
  else target = &cmd_final_;

  target->rate.record();
  target->linear_x = msg.linear.x;
  target->angular_z = msg.angular.z;
}

void DiagnosticsTracker::updateTfLinks(std::vector<TfLinkStatus> links)
{
  std::lock_guard<std::mutex> lock(mutex_);
  tf_links_ = std::move(links);
}

void DiagnosticsTracker::recordProbeResult(
  const std::string & key, double measured_hz, bool received_any)
{
  std::lock_guard<std::mutex> lock(mutex_);
  ProbeCache * target = nullptr;
  if (key == "scan") target = &probe_scan_;
  else if (key == "imu") target = &probe_imu_;
  else if (key == "odom_wheel") target = &probe_odom_wheel_;
  else if (key == "teleop") target = &probe_cmd_teleop_;
  else if (key == "nav") target = &probe_cmd_nav_;
  else if (key == "final") target = &probe_cmd_final_;
  if (!target) return;

  target->valid = true;
  target->ok = received_any;
  target->hz = received_any ? measured_hz : 0.0;
  target->updated_at = RateWindow::Clock::now();
}

nlohmann::json DiagnosticsTracker::buildSnapshotJson(
  const TeleopStatusSnapshot & teleop,
  const SystemMetricsSnapshot & sys,
  const WifiStatus & wifi,
  size_t ws_clients,
  const std::string & workflow_mode,
  const std::string & active_map,
  bool live_mode)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto now = RateWindow::Clock::now();

  auto useProbe = [&](const ProbeCache & p, const RateWindow & live_rate, int64_t stale_ms,
    std::string & out_status, double & out_hz, int64_t & out_age)
  {
    if (live_mode || !p.valid) {
      out_status = live_rate.statusStr(stale_ms, now);
      out_hz = roundN(live_rate.hz(now), 1);
      out_age = live_rate.ageMs(now);
      return;
    }
    const auto probe_age = std::chrono::duration_cast<std::chrono::milliseconds>(
      now - p.updated_at).count();
    if (probe_age > 6000) {
      out_status = "stale";
      out_hz = 0.0;
    } else {
      out_status = p.ok ? "ok" : "missing";
      out_hz = roundN(p.hz, 1);
    }
    out_age = probe_age;
  };

  // Compute IMU Euler angles on demand
  const double sinr_cosp = 2.0 * (imu_.qw * imu_.qx + imu_.qy * imu_.qz);
  const double cosr_cosp = 1.0 - 2.0 * (imu_.qx * imu_.qx + imu_.qy * imu_.qy);
  const double roll_deg = std::atan2(sinr_cosp, cosr_cosp) * kRadToDeg;

  const double sinp = 2.0 * (imu_.qw * imu_.qy - imu_.qz * imu_.qx);
  const double pitch_deg = ((std::abs(sinp) >= 1.0)
    ? std::copysign(3.14159265358979323846 / 2.0, sinp)
    : std::asin(sinp)) * kRadToDeg;

  const double siny_cosp = 2.0 * (imu_.qw * imu_.qz + imu_.qx * imu_.qy);
  const double cosy_cosp = 1.0 - 2.0 * (imu_.qy * imu_.qy + imu_.qz * imu_.qz);
  const double yaw_deg = std::atan2(siny_cosp, cosy_cosp) * kRadToDeg;

  auto buildOdomJson = [&](const OdomStats & o, const ProbeCache * probe) {
    std::string st;
    double hz = 0.0;
    int64_t age = -1;
    if (probe) {
      useProbe(*probe, o.rate, 1000, st, hz, age);
    } else {
      st = o.rate.statusStr(1000, now);
      hz = roundN(o.rate.hz(now), 1);
      age = o.rate.ageMs(now);
    }
    return nlohmann::json{
      {"status", st},
      {"hz", hz},
      {"age_ms", age},
      {"frame_id", o.frame_id},
      {"child_frame_id", o.child_frame_id},
      {"x", roundN(o.x, 3)},
      {"y", roundN(o.y, 3)},
      {"yaw_rad", roundN(o.yaw_rad, 3)},
      {"yaw_deg", roundN(o.yaw_rad * kRadToDeg, 1)},
      {"vx", roundN(o.vx, 3)},
      {"wz", roundN(o.wz, 3)},
      {"distance", roundN(o.total_distance, 3)}
    };
  };

  auto buildCmdJson = [&](const CmdStats & c, const ProbeCache & probe) {
    std::string st;
    double hz = 0.0;
    int64_t age = -1;
    useProbe(probe, c.rate, 600, st, hz, age);
    return nlohmann::json{
      {"status", st},
      {"hz", hz},
      {"age_ms", age},
      {"vx", roundN(c.linear_x, 3)},
      {"wz", roundN(c.angular_z, 3)}
    };
  };

  std::string scan_st, imu_st;
  double scan_hz = 0.0, imu_hz = 0.0;
  int64_t scan_age = -1, imu_age = -1;
  useProbe(probe_scan_, scan_.rate, 1500, scan_st, scan_hz, scan_age);
  useProbe(probe_imu_, imu_.rate, 1000, imu_st, imu_hz, imu_age);

  nlohmann::json tf_arr = nlohmann::json::array();
  for (const auto & l : tf_links_) {
    tf_arr.push_back({
      {"parent", l.parent_frame},
      {"child", l.child_frame},
      {"ok", l.ok},
      {"x", roundN(l.x, 3)},
      {"y", roundN(l.y, 3)},
      {"z", roundN(l.z, 3)},
      {"yaw_deg", roundN(l.yaw_deg, 1)},
      {"error", l.error}
    });
  }

  return nlohmann::json{
    {"type", "diagnostics_snapshot"},
    {"live_mode", live_mode},
    {"scan", {
      {"status", scan_st},
      {"hz", scan_hz},
      {"age_ms", scan_age},
      {"frame_id", scan_.frame_id},
      {"total_rays", scan_.total_rays},
      {"valid_rays", scan_.valid_rays},
      {"min_range", roundN(scan_.min_range, 3)},
      {"max_range", roundN(scan_.max_range, 3)},
      {"angle_min_deg", roundN(scan_.angle_min_deg, 1)},
      {"angle_max_deg", roundN(scan_.angle_max_deg, 1)}
    }},
    {"imu", {
      {"status", imu_st},
      {"hz", imu_hz},
      {"age_ms", imu_age},
      {"frame_id", imu_.frame_id},
      {"roll_deg", roundN(roll_deg, 1)},
      {"pitch_deg", roundN(pitch_deg, 1)},
      {"yaw_deg", roundN(yaw_deg, 1)},
      {"gx", roundN(imu_.gx, 3)},
      {"gy", roundN(imu_.gy, 3)},
      {"gz", roundN(imu_.gz, 3)},
      {"ax", roundN(imu_.ax, 3)},
      {"ay", roundN(imu_.ay, 3)},
      {"az", roundN(imu_.az, 3)}
    }},
    {"odom", buildOdomJson(odom_, nullptr)},
    {"odom_wheel", buildOdomJson(odom_wheel_, &probe_odom_wheel_)},
    {"battery", {
      {"status", battery_rate_.statusStr(5000, now)},
      {"age_ms", battery_rate_.ageMs(now)},
      {"voltage", roundN(battery_voltage_, 2)},
      {"percent", roundN(battery_percent_, 1)}
    }},
    {"control", {
      {"estop_active", teleop.estop_active},
      {"lease_active", teleop.lease_active},
      {"owner_id", teleop.owner_id},
      {"last_rx_age_ms", teleop.last_rx_age_ms},
      {"deadman_timeout_ms", teleop.deadman_timeout_ms},
      {"teleop_topic", buildCmdJson(cmd_teleop_, probe_cmd_teleop_)},
      {"nav_topic", buildCmdJson(cmd_nav_, probe_cmd_nav_)},
      {"final_topic", buildCmdJson(cmd_final_, probe_cmd_final_)}
    }},
    {"tf", tf_arr},
    {"system", {
      {"cpu", sys.cpu_percent},
      {"ram", sys.ram_percent},
      {"ram_used_mb", roundN(sys.ram_used_mb, 0)},
      {"ram_total_mb", roundN(sys.ram_total_mb, 0)},
      {"disk", sys.disk_percent},
      {"cpu_temp_c", sys.cpu_temp_c},
      {"tx_kbps", sys.tx_kbps},
      {"rx_kbps", sys.rx_kbps},
      {"ip", sys.ip_address},
      {"wifi_interface", wifi.interface_name},
      {"wifi_mode", wifi.mode},
      {"ssid", wifi.ssid},
      {"signal", wifi.signal},
      {"ws_clients", ws_clients},
      {"workflow_mode", workflow_mode},
      {"active_map", active_map}
    }}
  };
}

}  // namespace hbot_web
