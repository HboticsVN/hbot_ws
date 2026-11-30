#pragma once

#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

#include "hbot_web/types.hpp"

namespace hbot_web {

struct WatchdogTickResult {
  bool should_publish{false};
  TwistCmd cmd{};
  bool timeout_triggered{false};
  ClientId timed_out_client{0};
};

struct TeleopStatusSnapshot {
  bool estop_active{false};
  bool lease_active{false};
  ClientId owner_id{0};
  double target_linear_x{0.0};
  double target_angular_z{0.0};
  int64_t last_rx_age_ms{-1};
  double max_linear{1.0};
  double max_angular{2.5};
  int64_t deadman_timeout_ms{300};
};

// Thread-safe Teleop Lease & Deadman Watchdog.
//
// Rules:
// 1. Only one client can hold the teleop lease at a time.
// 2. While a client holds the lease (non-zero velocity), the backend publishes
//    the commanded velocity on every 20Hz tick as long as a teleop or heartbeat
//    packet has arrived within `deadman_timeout` (default 300ms).
// 3. When the client releases the joystick (zero velocity / stop), disconnects,
//    or misses heartbeats past `deadman_timeout`, the watchdog emits a short
//    braking burst of zero Twist messages (to smoothly ramp velocity_smoother
//    down to 0) and then stops publishing so twist_mux yields back to Nav2.
// 4. E-Stop can be toggled by ANY client and overrides everything by publishing
//    zero Twist continuously at 20Hz.
class TeleopWatchdog {
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  explicit TeleopWatchdog(
    std::chrono::milliseconds deadman_timeout = std::chrono::milliseconds(300),
    double max_linear = 1.0,
    double max_angular = 2.5,
    int stop_burst_ticks = 4);

  // Returns true if accepted, false if rejected (e.g., E-Stop active or another owner holds lease).
  bool onTeleopCommand(
    ClientId client_id, double linear_x, double angular_z,
    TimePoint now = Clock::now());

  // Heartbeat keeps an active lease alive while the joystick is held steady.
  bool onHeartbeat(ClientId client_id, TimePoint now = Clock::now());

  // Explicit stop from client (joystick snapped back to zero or tab lost focus).
  bool onTeleopStop(ClientId client_id, TimePoint now = Clock::now());

  // Immediate safety stop if the active driving client disconnects.
  bool onClientDisconnected(ClientId client_id, TimePoint now = Clock::now());

  // Global E-Stop toggle (any client may trigger).
  void setEstop(bool active, TimePoint now = Clock::now());
  bool isEstopActive() const;

  // Periodic tick (called at 20Hz by ROS timer).
  WatchdogTickResult tick(TimePoint now = Clock::now());

  TeleopStatusSnapshot getStatus(TimePoint now = Clock::now()) const;

private:
  double clamp(double v, double limit) const;

  mutable std::mutex mutex_;
  std::chrono::milliseconds deadman_timeout_;
  double max_linear_;
  double max_angular_;
  int stop_burst_ticks_;

  bool estop_active_{false};
  bool lease_active_{false};
  ClientId owner_id_{0};
  TwistCmd target_cmd_{};
  TimePoint last_rx_time_{};
  int remaining_stop_bursts_{0};
};

}  // namespace hbot_web
