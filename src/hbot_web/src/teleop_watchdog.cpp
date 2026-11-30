#include "hbot_web/teleop_watchdog.hpp"

#include <algorithm>
#include <cmath>

namespace hbot_web {

namespace {
constexpr double kZeroEps = 1e-4;
}  // namespace

TeleopWatchdog::TeleopWatchdog(
  std::chrono::milliseconds deadman_timeout,
  double max_linear,
  double max_angular,
  int stop_burst_ticks)
: deadman_timeout_(deadman_timeout),
  max_linear_(std::abs(max_linear)),
  max_angular_(std::abs(max_angular)),
  stop_burst_ticks_(std::max(1, stop_burst_ticks))
{
}

double TeleopWatchdog::clamp(double v, double limit) const
{
  if (!std::isfinite(v)) {
    return 0.0;
  }
  return std::clamp(v, -limit, limit);
}

bool TeleopWatchdog::onTeleopCommand(
  ClientId client_id, double linear_x, double angular_z, TimePoint now)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (estop_active_) {
    return false;
  }

  const double lx = clamp(linear_x, max_linear_);
  const double az = clamp(angular_z, max_angular_);
  const bool is_zero = (std::abs(lx) < kZeroEps && std::abs(az) < kZeroEps);

  if (lease_active_ && owner_id_ != client_id) {
    // Allow stealing only if current owner already timed out
    if ((now - last_rx_time_) <= deadman_timeout_) {
      return false;
    }
    lease_active_ = false;
    owner_id_ = 0;
  }

  if (is_zero) {
    if (lease_active_ && owner_id_ == client_id) {
      lease_active_ = false;
      owner_id_ = 0;
      target_cmd_ = {0.0, 0.0};
      remaining_stop_bursts_ = stop_burst_ticks_;
    }
    return true;
  }

  lease_active_ = true;
  owner_id_ = client_id;
  target_cmd_ = {lx, az};
  last_rx_time_ = now;
  remaining_stop_bursts_ = 0;
  return true;
}

bool TeleopWatchdog::onHeartbeat(ClientId client_id, TimePoint now)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (estop_active_) {
    return false;
  }
  if (lease_active_ && owner_id_ == client_id) {
    last_rx_time_ = now;
    return true;
  }
  return false;
}

bool TeleopWatchdog::onTeleopStop(ClientId client_id, TimePoint now)
{
  (void)now;
  std::lock_guard<std::mutex> lock(mutex_);
  if (lease_active_ && owner_id_ == client_id) {
    lease_active_ = false;
    owner_id_ = 0;
    target_cmd_ = {0.0, 0.0};
    remaining_stop_bursts_ = stop_burst_ticks_;
    return true;
  }
  return false;
}

bool TeleopWatchdog::onClientDisconnected(ClientId client_id, TimePoint now)
{
  (void)now;
  std::lock_guard<std::mutex> lock(mutex_);
  if (lease_active_ && owner_id_ == client_id) {
    lease_active_ = false;
    owner_id_ = 0;
    target_cmd_ = {0.0, 0.0};
    remaining_stop_bursts_ = stop_burst_ticks_;
    return true;
  }
  return false;
}

void TeleopWatchdog::setEstop(bool active, TimePoint now)
{
  (void)now;
  std::lock_guard<std::mutex> lock(mutex_);
  estop_active_ = active;
  if (active) {
    lease_active_ = false;
    owner_id_ = 0;
    target_cmd_ = {0.0, 0.0};
    remaining_stop_bursts_ = 0;
  } else {
    // Emit a short zero burst when releasing E-Stop so transitions remain clean
    remaining_stop_bursts_ = 1;
  }
}

bool TeleopWatchdog::isEstopActive() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return estop_active_;
}

WatchdogTickResult TeleopWatchdog::tick(TimePoint now)
{
  std::lock_guard<std::mutex> lock(mutex_);
  WatchdogTickResult res;

  if (estop_active_) {
    res.should_publish = true;
    res.cmd = {0.0, 0.0};
    return res;
  }

  if (lease_active_) {
    const auto elapsed = now - last_rx_time_;
    if (elapsed > deadman_timeout_) {
      res.timeout_triggered = true;
      res.timed_out_client = owner_id_;
      lease_active_ = false;
      owner_id_ = 0;
      target_cmd_ = {0.0, 0.0};
      remaining_stop_bursts_ = stop_burst_ticks_ - 1;
      res.should_publish = true;
      res.cmd = {0.0, 0.0};
      return res;
    }
    res.should_publish = true;
    res.cmd = target_cmd_;
    return res;
  }

  if (remaining_stop_bursts_ > 0) {
    --remaining_stop_bursts_;
    res.should_publish = true;
    res.cmd = {0.0, 0.0};
    return res;
  }

  return res;
}

TeleopStatusSnapshot TeleopWatchdog::getStatus(TimePoint now) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  TeleopStatusSnapshot snap;
  snap.estop_active = estop_active_;
  snap.lease_active = lease_active_;
  snap.owner_id = owner_id_;
  snap.target_linear_x = target_cmd_.linear_x;
  snap.target_angular_z = target_cmd_.angular_z;
  snap.max_linear = max_linear_;
  snap.max_angular = max_angular_;
  snap.deadman_timeout_ms = deadman_timeout_.count();
  if (lease_active_) {
    snap.last_rx_age_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      now - last_rx_time_).count();
  }
  return snap;
}

}  // namespace hbot_web
