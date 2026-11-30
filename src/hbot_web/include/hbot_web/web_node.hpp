#pragma once

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/float32.hpp>

#if __has_include(<tf2_ros/buffer.hpp>)
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#else
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#endif

#include "hbot_web/diagnostics_tracker.hpp"
#include "hbot_web/launch_manager.hpp"
#include "hbot_web/map_store.hpp"
#include "hbot_web/sys_metrics.hpp"
#include "hbot_web/teleop_watchdog.hpp"
#include "hbot_web/wifi_manager.hpp"
#include "hbot_web/ws_server.hpp"

namespace hbot_web {

class WebNode : public rclcpp::Node {
public:
  WebNode();
  ~WebNode() override;

  bool startServer();
  void stopAll();

private:
  // ROS callbacks
  void onBatteryVoltage(const std_msgs::msg::Float32::SharedPtr msg);
  void onBatteryPercent(const std_msgs::msg::Float32::SharedPtr msg);
  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
  void onOdomWheel(const nav_msgs::msg::Odometry::SharedPtr msg);
  void onImu(const sensor_msgs::msg::Imu::SharedPtr msg);
  void onMap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void onAmclPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  void onPlan(const nav_msgs::msg::Path::SharedPtr msg);

  // ROS timers
  void onWatchdogTimer();       // 20Hz teleop publish + deadman timeout
  void onTfTimer();             // 10Hz robot/laser pose + TF diagnostics (lazy)
  void onDiagnosticsTimer();    // 2Hz Lite / 5Hz Live diagnostics broadcast (lazy)
  void onSystemMetricsTimer();  // 1Hz system + cached WiFi metrics (lazy)
  void onProbeTimer();          // Burst GenericSubscription probe state machine (Lite diag)

  // WebSocket handlers
  void onWsConnect(ClientId client_id);
  void onWsDisconnect(ClientId client_id);
  void onWsMessage(ClientId client_id, const std::string & raw_msg);

  // Helpers
  void syncRosSubscriptions();
  void stopProbeSubscriptions();
  void startProbeBurst();
  void finishProbeBurst();
  void sendInitialState(ClientId client_id);
  void broadcastBattery();
  void broadcastModeStatus(const std::string & message = "");
  void broadcastMapsList();
  nlohmann::json buildMapsListJson();
  std::string resolvePackageSubdir(const std::string & override_path, const std::string & subdir);

  // Parameters
  std::string host_;
  uint16_t port_{80};
  std::string cmd_vel_topic_;
  std::string battery_voltage_topic_;
  std::string battery_percent_topic_;
  bool use_sim_time_{false};
  int deadman_timeout_ms_{300};
  double max_linear_vel_{1.0};
  double max_angular_vel_{2.5};
  std::string web_root_;
  std::string scripts_dir_;
  std::string maps_dir_;

  // ROS Publishers & Subscribers
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_pub_;

  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr bat_volt_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr bat_pct_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_wheel_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_pose_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_teleop_mon_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_nav_mon_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_final_mon_sub_;

  // Zero-deserialization burst probes for Lite /diagnostics mode
  struct BurstProbeState {
    std::string key;
    rclcpp::GenericSubscription::SharedPtr sub;
    uint32_t count{0};
    std::chrono::steady_clock::time_point first_t{};
    std::chrono::steady_clock::time_point last_t{};
  };
  std::vector<BurstProbeState> burst_probes_;
  bool probe_window_open_{false};
  int probe_ticks_elapsed_{0};

  // TF2 (shares this node's executor — spin_thread=false)
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // Timers (all except watchdog_timer_ are created lazily on demand)
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  rclcpp::TimerBase::SharedPtr diag_timer_;
  rclcpp::TimerBase::SharedPtr sys_timer_;
  rclcpp::TimerBase::SharedPtr probe_timer_;
  bool diag_timer_live_rate_{false};

  // Core subsystems
  std::unique_ptr<TeleopWatchdog> watchdog_;
  std::unique_ptr<DiagnosticsTracker> diagnostics_;
  std::unique_ptr<SysMetrics> sys_metrics_;
  std::unique_ptr<WifiManager> wifi_manager_;
  std::unique_ptr<MapStore> map_store_;
  std::unique_ptr<LaunchManager> launch_manager_;
  std::unique_ptr<WsServer> ws_server_;

  // Cached state
  std::mutex sub_mutex_;
  std::atomic<bool> subs_dirty_{true};
  std::mutex state_mutex_;
  double battery_voltage_{0.0};
  double battery_percent_{0.0};
  std::string scan_frame_id_{"laser"};
  SystemMetricsSnapshot last_sys_metrics_;
  std::vector<uint8_t> cached_map_frame_;
  std::chrono::steady_clock::time_point last_scan_broadcast_{};
  std::chrono::steady_clock::time_point last_odom_broadcast_{};
  bool last_odom_was_zero_{false};
};

}  // namespace hbot_web
