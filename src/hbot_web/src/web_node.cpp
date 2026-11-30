#include "hbot_web/web_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <thread>

namespace fs = std::filesystem;

namespace hbot_web {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

double normalizeAngle(double a)
{
  while (a > kPi) a -= 2.0 * kPi;
  while (a < -kPi) a += 2.0 * kPi;
  return a;
}

double quatToYaw(double x, double y, double z, double w)
{
  return normalizeAngle(std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)));
}

double roundN(double v, int decimals)
{
  if (!std::isfinite(v)) return 0.0;
  double p = std::pow(10.0, decimals);
  return std::round(v * p) / p;
}

bool isSafeMapName(const std::string & name)
{
  if (name.empty() || name.size() > 64) {
    return false;
  }
  for (unsigned char c : name) {
    if (!std::isalnum(c) && c != '_' && c != '-') {
      return false;
    }
  }
  return true;
}

}  // namespace

WebNode::WebNode()
: rclcpp::Node("hbot_web_node")
{
  // Declare parameters (100% backward-compatible with base_bringup.launch.py)
  host_ = this->declare_parameter<std::string>("host", "0.0.0.0");
  port_ = static_cast<uint16_t>(this->declare_parameter<int>("port", 80));
  cmd_vel_topic_ = this->declare_parameter<std::string>("cmd_vel_topic", "cmd_vel");
  battery_voltage_topic_ = this->declare_parameter<std::string>("battery_voltage_topic", "battery/voltage");
  battery_percent_topic_ = this->declare_parameter<std::string>("battery_percent_topic", "battery/percent");
  if (!this->has_parameter("use_sim_time")) {
    this->declare_parameter<bool>("use_sim_time", false);
  }
  use_sim_time_ = this->get_parameter("use_sim_time").as_bool();

  deadman_timeout_ms_ = this->declare_parameter<int>("deadman_timeout_ms", 300);
  max_linear_vel_ = this->declare_parameter<double>("max_linear_vel", 1.0);
  max_angular_vel_ = this->declare_parameter<double>("max_angular_vel", 2.5);
  const std::string maps_dir_param = this->declare_parameter<std::string>("maps_dir", "");
  const std::string web_root_param = this->declare_parameter<std::string>("web_root", "");
  const std::string scripts_dir_param = this->declare_parameter<std::string>("scripts_dir", "");

  web_root_ = resolvePackageSubdir(web_root_param, "web");
  scripts_dir_ = resolvePackageSubdir(scripts_dir_param, "scripts");
  maps_dir_ = MapStore::resolveDefaultMapsDir(maps_dir_param);

  RCLCPP_INFO(
    this->get_logger(),
    "Starting C++ hbot_web_node on %s:%u (sim_time=%s, deadman=%dms, web_root=%s, maps_dir=%s)",
    host_.c_str(), port_, use_sim_time_ ? "true" : "false",
    deadman_timeout_ms_, web_root_.c_str(), maps_dir_.c_str());

  // Initialize subsystems
  watchdog_ = std::make_unique<TeleopWatchdog>(
    std::chrono::milliseconds(deadman_timeout_ms_), max_linear_vel_, max_angular_vel_, 4);
  diagnostics_ = std::make_unique<DiagnosticsTracker>();
  sys_metrics_ = std::make_unique<SysMetrics>();
  wifi_manager_ = std::make_unique<WifiManager>();
  map_store_ = std::make_unique<MapStore>(maps_dir_);
  map_store_->init();
  launch_manager_ = std::make_unique<LaunchManager>(scripts_dir_, use_sim_time_);
  ws_server_ = std::make_unique<WsServer>(host_, port_, web_root_, 1);

  ws_server_->setConnectHandler([this](ClientId id) { onWsConnect(id); });
  ws_server_->setDisconnectHandler([this](ClientId id) { onWsDisconnect(id); });
  ws_server_->setTextMessageHandler(
    [this](ClientId id, const std::string & msg) { onWsMessage(id, msg); });

  // Publishers (always alive for instant teleop / E-Stop / Nav2 commands)
  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
  initial_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 10);
  goal_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("goal_pose", 10);

  // Subscriptions, TF listener, and non-safety timers are created lazily on-demand
  // in syncRosSubscriptions() based on active WebSocket client channels.

  // Watchdog timer stays active at 20Hz (handles 300ms deadman + E-Stop + lazy sub sync)
  watchdog_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),
    [this]() { onWatchdogTimer(); });

  wifi_manager_->startPolling(15, [this]() {
    return ws_server_ && ws_server_->hasSubscribers(CH_SYSTEM | CH_WIFI | CH_DIAGNOSTICS);
  });
}

WebNode::~WebNode()
{
  stopAll();
}

std::string WebNode::resolvePackageSubdir(
  const std::string & override_path, const std::string & subdir)
{
  std::error_code ec;
  if (!override_path.empty() && fs::exists(override_path, ec) && !ec) {
    return override_path;
  }
  try {
    auto share = ament_index_cpp::get_package_share_directory("hbot_web");
    fs::path p = fs::path(share) / subdir;
    if (fs::exists(p, ec) && !ec) {
      return p.string();
    }
  } catch (...) {
  }
  // Dev fallback relative to current working directory
  fs::path dev_p = fs::path("src") / "hbot_web" / subdir;
  if (fs::exists(dev_p, ec) && !ec) {
    return dev_p.string();
  }
  return subdir;
}

bool WebNode::startServer()
{
  if (!ws_server_->start()) {
    RCLCPP_ERROR(this->get_logger(), "Failed to start HTTP/WS server on %s:%u", host_.c_str(), port_);
    return false;
  }
  RCLCPP_INFO(this->get_logger(), "HTTP/WS server listening on http://%s:%u", host_.c_str(), port_);
  return true;
}

void WebNode::stopAll()
{
  stopProbeSubscriptions();
  if (wifi_manager_) {
    wifi_manager_->stopPolling();
  }
  if (ws_server_) {
    ws_server_->stop();
  }
  if (launch_manager_) {
    launch_manager_->stopActiveLaunch();
  }
}

void WebNode::stopProbeSubscriptions()
{
  for (auto & p : burst_probes_) {
    p.sub.reset();
    p.count = 0;
  }
  burst_probes_.clear();
  probe_window_open_ = false;
}

void WebNode::startProbeBurst()
{
  stopProbeSubscriptions();

  auto sensor_qos = rclcpp::SensorDataQoS();
  auto default_qos = rclcpp::QoS(10);

  struct Spec {
    std::string key;
    std::string topic;
    std::string type;
    rclcpp::QoS qos;
  };
  std::vector<Spec> specs = {
    {"imu", "imu", "sensor_msgs/msg/Imu", sensor_qos},
    {"odom_wheel", "odom_wheel", "nav_msgs/msg/Odometry", default_qos},
    {"teleop", cmd_vel_topic_, "geometry_msgs/msg/Twist", default_qos},
    {"nav", "cmd_vel_nav_smoothed", "geometry_msgs/msg/Twist", default_qos},
    {"final", "cmd_vel", "geometry_msgs/msg/Twist", default_qos},
  };
  // Only probe /scan generically if full scan_sub_ isn't already open for /
  if (!scan_sub_) {
    specs.push_back({"scan", "scan", "sensor_msgs/msg/LaserScan", sensor_qos});
  }

  burst_probes_.resize(specs.size());
  for (size_t i = 0; i < specs.size(); ++i) {
    burst_probes_[i].key = specs[i].key;
    burst_probes_[i].count = 0;
    try {
      burst_probes_[i].sub = this->create_generic_subscription(
        specs[i].topic, specs[i].type, specs[i].qos,
        [this, i](std::shared_ptr<rclcpp::SerializedMessage>) {
          if (i >= burst_probes_.size()) return;
          const auto now = std::chrono::steady_clock::now();
          auto & st = burst_probes_[i];
          if (st.count == 0) st.first_t = now;
          st.last_t = now;
          ++st.count;
        });
    } catch (...) {
    }
  }
  probe_window_open_ = true;
}

void WebNode::finishProbeBurst()
{
  if (!probe_window_open_) return;

  for (auto & st : burst_probes_) {
    double hz = 0.0;
    bool ok = (st.count > 0);
    if (st.count >= 2) {
      const double span = std::chrono::duration<double>(st.last_t - st.first_t).count();
      hz = (span > 0.005) ? (static_cast<double>(st.count - 1) / span) : (static_cast<double>(st.count) / 0.5);
    } else if (st.count == 1) {
      hz = 2.0;  // 1 sample in 0.5s window (~1-2Hz topic)
    }
    diagnostics_->recordProbeResult(st.key, hz, ok);
    st.sub.reset();
  }
  burst_probes_.clear();
  probe_window_open_ = false;
}

void WebNode::onProbeTimer()
{
  // 500ms tick -> 1 tick open (0.5s), 5 ticks idle (2.5s) => 3.0s cycle (~16.7% duty cycle!)
  if (!ws_server_ || !ws_server_->hasSubscribers(CH_DIAGNOSTICS) || ws_server_->hasSubscribers(CH_DIAG_LIVE)) {
    stopProbeSubscriptions();
    probe_timer_.reset();
    return;
  }

  if (probe_window_open_) {
    finishProbeBurst();
    probe_ticks_elapsed_ = 0;
  } else {
    ++probe_ticks_elapsed_;
    if (probe_ticks_elapsed_ >= 5) {
      startProbeBurst();
    }
  }
}

void WebNode::syncRosSubscriptions()
{
  std::lock_guard<std::mutex> lock(sub_mutex_);
  if (!ws_server_) {
    return;
  }

  const bool need_any = ws_server_->clientCount() > 0;
  const bool need_map = ws_server_->hasSubscribers(CH_MAP);
  const bool need_diag_live = ws_server_->hasSubscribers(CH_DIAG_LIVE);
  const bool need_diag_lite = ws_server_->hasSubscribers(CH_DIAGNOSTICS) && !need_diag_live;
  const bool need_diag_any = need_diag_live || need_diag_lite;
  const bool need_scan = need_map || need_diag_live || ws_server_->hasSubscribers(CH_SCAN_BIN);
  const bool need_tf = need_map || need_diag_any;
  const bool need_sys = ws_server_->hasSubscribers(CH_SYSTEM | CH_DIAGNOSTICS);

  auto sensor_qos = rclcpp::SensorDataQoS();
  auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();

  // Basic telemetry (battery + /odom) — only active while at least 1 client is connected
  if (need_any) {
    if (!bat_volt_sub_) {
      bat_volt_sub_ = this->create_subscription<std_msgs::msg::Float32>(
        battery_voltage_topic_, 10,
        [this](const std_msgs::msg::Float32::SharedPtr msg) { onBatteryVoltage(msg); });
    }
    if (!bat_pct_sub_) {
      bat_pct_sub_ = this->create_subscription<std_msgs::msg::Float32>(
        battery_percent_topic_, 10,
        [this](const std_msgs::msg::Float32::SharedPtr msg) { onBatteryPercent(msg); });
    }
    if (!odom_sub_) {
      odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "odom", 10,
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) { onOdom(msg); });
    }
  } else {
    bat_volt_sub_.reset();
    bat_pct_sub_.reset();
    odom_sub_.reset();
  }

  // LiDAR /scan — only on / or Live /diagnostics
  if (need_scan) {
    if (!scan_sub_) {
      scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "scan", sensor_qos,
        [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) { onScan(msg); });
    }
  } else {
    scan_sub_.reset();
  }

  // Map, AMCL pose, Nav2 plan — only on /
  if (need_map) {
    if (!map_sub_) {
      map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "map", map_qos,
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) { onMap(msg); });
    }
    if (!amcl_pose_sub_) {
      amcl_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "amcl_pose", 10,
        [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) { onAmclPose(msg); });
    }
    if (!plan_sub_) {
      plan_sub_ = this->create_subscription<nav_msgs::msg::Path>(
        "plan", 10,
        [this](const nav_msgs::msg::Path::SharedPtr msg) { onPlan(msg); });
    }
  } else {
    map_sub_.reset();
    amcl_pose_sub_.reset();
    plan_sub_.reset();
  }

  // High-frequency /imu (200Hz), /odom_wheel, /cmd_vel* monitors — ONLY when Live Details is enabled!
  if (need_diag_live) {
    stopProbeSubscriptions();
    probe_timer_.reset();

    if (!imu_sub_) {
      imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
        "imu", sensor_qos,
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) { onImu(msg); });
    }
    if (!odom_wheel_sub_) {
      odom_wheel_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "odom_wheel", 10,
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) { onOdomWheel(msg); });
    }
    if (!cmd_vel_teleop_mon_sub_) {
      cmd_vel_teleop_mon_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        cmd_vel_topic_, 10,
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
          diagnostics_->onCmdVel("teleop", *msg);
        });
    }
    if (!cmd_vel_nav_mon_sub_) {
      cmd_vel_nav_mon_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel_nav_smoothed", 10,
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
          diagnostics_->onCmdVel("nav", *msg);
        });
    }
    if (!cmd_vel_final_mon_sub_) {
      cmd_vel_final_mon_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10,
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
          diagnostics_->onCmdVel("final", *msg);
        });
    }
  } else {
    imu_sub_.reset();
    odom_wheel_sub_.reset();
    cmd_vel_teleop_mon_sub_.reset();
    cmd_vel_nav_mon_sub_.reset();
    cmd_vel_final_mon_sub_.reset();

    if (need_diag_lite) {
      if (!probe_timer_) {
        // Kick off an immediate 0.5s burst probe so /diagnostics shows Hz right away
        startProbeBurst();
        probe_ticks_elapsed_ = 0;
        probe_timer_ = this->create_wall_timer(
          std::chrono::milliseconds(500),
          [this]() { onProbeTimer(); });
      }
    } else {
      stopProbeSubscriptions();
      probe_timer_.reset();
    }
  }

  // TF2 Listener attached to this node (spin_thread=false -> 0 extra node/thread!)
  if (need_tf) {
    if (!tf_buffer_) {
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, false);
    }
    if (!tf_timer_) {
      tf_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(need_map ? 100 : 500),
        [this]() { onTfTimer(); });
    }
  } else {
    tf_timer_.reset();
    tf_listener_.reset();
    tf_buffer_.reset();
  }

  // Lazy diagnostics snapshot timer: 2Hz in Lite mode, 5Hz in Live mode
  if (need_diag_any) {
    if (!diag_timer_ || diag_timer_live_rate_ != need_diag_live) {
      diag_timer_live_rate_ = need_diag_live;
      diag_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(need_diag_live ? 200 : 500),
        [this]() { onDiagnosticsTimer(); });
    }
  } else {
    diag_timer_.reset();
  }

  // Lazy 1Hz system metrics timer — NOT created when only /manual is open!
  if (need_sys) {
    if (!sys_timer_) {
      sys_timer_ = this->create_wall_timer(
        std::chrono::seconds(1),
        [this]() { onSystemMetricsTimer(); });
    }
  } else {
    sys_timer_.reset();
  }
}

void WebNode::onBatteryVoltage(const std_msgs::msg::Float32::SharedPtr msg)
{
  diagnostics_->onBatteryVoltage(msg->data);
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    battery_voltage_ = msg->data;
  }
  broadcastBattery();
}

void WebNode::onBatteryPercent(const std_msgs::msg::Float32::SharedPtr msg)
{
  diagnostics_->onBatteryPercent(msg->data);
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    battery_percent_ = msg->data;
  }
  broadcastBattery();
}

void WebNode::broadcastBattery()
{
  if (!ws_server_->hasSubscribers(CH_BASIC)) {
    return;
  }
  double v = 0.0, p = 0.0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    v = battery_voltage_;
    p = battery_percent_;
  }
  nlohmann::json j = {
    {"type", "battery_status"},
    {"voltage", roundN(v, 2)},
    {"percent", roundN(p, 1)}
  };
  ws_server_->broadcastText(CH_BASIC, j.dump());
}

void WebNode::onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  diagnostics_->onOdom(*msg, false);
  if (!ws_server_->hasSubscribers(CH_BASIC | CH_MAP)) {
    return;
  }

  const double vx = msg->twist.twist.linear.x;
  const double wz = msg->twist.twist.angular.z;
  const bool is_zero = (std::abs(vx) < 1e-3 && std::abs(wz) < 1e-3);

  // Throttle odom UI broadcasts to 10Hz while moving, 1Hz while stationary
  const auto now = std::chrono::steady_clock::now();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const auto min_gap = (is_zero && last_odom_was_zero_)
      ? std::chrono::milliseconds(1000)
      : std::chrono::milliseconds(100);
    if (now - last_odom_broadcast_ < min_gap) {
      return;
    }
    last_odom_broadcast_ = now;
    last_odom_was_zero_ = is_zero;
  }

  const double yaw = quatToYaw(
    msg->pose.pose.orientation.x,
    msg->pose.pose.orientation.y,
    msg->pose.pose.orientation.z,
    msg->pose.pose.orientation.w);

  nlohmann::json j = {
    {"type", "odom_status"},
    {"vx", roundN(vx, 3)},
    {"wz", roundN(wz, 3)},
    {"x", roundN(msg->pose.pose.position.x, 3)},
    {"y", roundN(msg->pose.pose.position.y, 3)},
    {"yaw", roundN(yaw, 3)}
  };
  ws_server_->broadcastText(CH_BASIC | CH_MAP, j.dump());
}

void WebNode::onOdomWheel(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  diagnostics_->onOdom(*msg, true);
}

void WebNode::onImu(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  diagnostics_->onImu(*msg);
}

void WebNode::onMap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  const float origin_yaw = static_cast<float>(quatToYaw(
    msg->info.origin.orientation.x,
    msg->info.origin.orientation.y,
    msg->info.origin.orientation.z,
    msg->info.origin.orientation.w));

  auto bin = buildMapBinaryFrame(
    msg->info.width,
    msg->info.height,
    msg->info.resolution,
    static_cast<float>(msg->info.origin.position.x),
    static_cast<float>(msg->info.origin.position.y),
    origin_yaw,
    msg->data);

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    cached_map_frame_ = bin;
  }

  if (ws_server_->hasSubscribers(CH_MAP)) {
    ws_server_->broadcastBinary(CH_MAP, bin);
  }
}

void WebNode::onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  diagnostics_->onScan(*msg);
  if (!msg->header.frame_id.empty()) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    scan_frame_id_ = msg->header.frame_id;
  }

  if (!ws_server_->hasSubscribers(CH_MAP | CH_SCAN_BIN)) {
    return;
  }

  // Throttle binary scan stream to 10Hz
  const auto now = std::chrono::steady_clock::now();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (now - last_scan_broadcast_ < std::chrono::milliseconds(100)) {
      return;
    }
    last_scan_broadcast_ = now;
  }

  auto bin = buildScanBinaryFrame(
    msg->angle_min, msg->angle_increment, msg->range_min, msg->range_max, msg->ranges);
  ws_server_->broadcastBinary(CH_MAP | CH_SCAN_BIN, bin);
}

void WebNode::onAmclPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  if (!ws_server_->hasSubscribers(CH_MAP)) {
    return;
  }
  const double yaw = quatToYaw(
    msg->pose.pose.orientation.x,
    msg->pose.pose.orientation.y,
    msg->pose.pose.orientation.z,
    msg->pose.pose.orientation.w);

  nlohmann::json j = {
    {"type", "amcl_pose_status"},
    {"x", roundN(msg->pose.pose.position.x, 3)},
    {"y", roundN(msg->pose.pose.position.y, 3)},
    {"yaw", roundN(yaw, 3)}
  };
  ws_server_->broadcastText(CH_MAP, j.dump());
}

void WebNode::onPlan(const nav_msgs::msg::Path::SharedPtr msg)
{
  if (!ws_server_->hasSubscribers(CH_MAP)) {
    return;
  }
  nlohmann::json pts = nlohmann::json::array();
  for (const auto & p : msg->poses) {
    pts.push_back({
      {"x", roundN(p.pose.position.x, 3)},
      {"y", roundN(p.pose.position.y, 3)}
    });
  }
  nlohmann::json j = {
    {"type", "plan_status"},
    {"points", pts}
  };
  ws_server_->broadcastText(CH_MAP, j.dump());
}

void WebNode::onWatchdogTimer()
{
  if (subs_dirty_.exchange(false, std::memory_order_relaxed)) {
    syncRosSubscriptions();
  }

  const auto tick = watchdog_->tick();
  if (tick.should_publish) {
    geometry_msgs::msg::Twist tw;
    tw.linear.x = tick.cmd.linear_x;
    tw.angular.z = tick.cmd.angular_z;
    cmd_vel_pub_->publish(tw);
  }

  if (tick.timeout_triggered) {
    RCLCPP_WARN(
      this->get_logger(),
      "Teleop deadman timeout (%dms) for client #%lu — robot stopped automatically.",
      deadman_timeout_ms_, static_cast<unsigned long>(tick.timed_out_client));
    nlohmann::json j = {
      {"type", "teleop_timeout"},
      {"client_id", tick.timed_out_client},
      {"timeout_ms", deadman_timeout_ms_},
      {"message", "Connection heartbeat timeout — robot stopped safely"}
    };
    ws_server_->broadcastText(CH_TELEOP | CH_BASIC, j.dump());
  }
}

void WebNode::onTfTimer()
{
  if (!tf_buffer_) {
    return;
  }
  const bool need_map = ws_server_->hasSubscribers(CH_MAP);
  const bool need_diag = ws_server_->hasSubscribers(CH_DIAGNOSTICS);
  if (!need_map && !need_diag) {
    return;
  }

  std::string laser_frame;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    laser_frame = scan_frame_id_;
  }

  if (need_diag) {
    const std::vector<std::pair<std::string, std::string>> pairs = {
      {"map", "odom"},
      {"odom", "base_footprint"},
      {"base_footprint", laser_frame.empty() ? "laser" : laser_frame},
      {"base_footprint", "imu_link"}
    };
    std::vector<TfLinkStatus> statuses;
    statuses.reserve(pairs.size());
    for (const auto & pr : pairs) {
      TfLinkStatus st;
      st.parent_frame = pr.first;
      st.child_frame = pr.second;
      try {
        auto tf = tf_buffer_->lookupTransform(pr.first, pr.second, tf2::TimePointZero);
        st.ok = true;
        st.x = tf.transform.translation.x;
        st.y = tf.transform.translation.y;
        st.z = tf.transform.translation.z;
        st.yaw_deg = quatToYaw(
          tf.transform.rotation.x, tf.transform.rotation.y,
          tf.transform.rotation.z, tf.transform.rotation.w) * kRadToDeg;
      } catch (const std::exception & e) {
        st.ok = false;
        st.error = e.what();
      }
      statuses.push_back(std::move(st));
    }
    diagnostics_->updateTfLinks(std::move(statuses));
  }

  if (need_map) {
    std::string used_frame;
    double bx = 0.0, by = 0.0, byaw = 0.0;
    bool got_base = false;

    for (const char * frame : {"map", "odom"}) {
      try {
        auto t = tf_buffer_->lookupTransform(frame, "base_footprint", tf2::TimePointZero);
        bx = t.transform.translation.x;
        by = t.transform.translation.y;
        byaw = quatToYaw(
          t.transform.rotation.x, t.transform.rotation.y,
          t.transform.rotation.z, t.transform.rotation.w);
        used_frame = frame;
        got_base = true;
        break;
      } catch (...) {
      }
    }

    if (!got_base) {
      return;
    }

    nlohmann::json payload = {
      {"type", "map_pose_status"},
      {"x", roundN(bx, 3)},
      {"y", roundN(by, 3)},
      {"yaw", roundN(byaw, 3)},
      {"frame", used_frame}
    };

    const std::vector<std::string> laser_candidates = {laser_frame, "laser", "base_scan"};
    for (const auto & lf : laser_candidates) {
      if (lf.empty()) continue;
      try {
        auto tl = tf_buffer_->lookupTransform(used_frame, lf, tf2::TimePointZero);
        payload["laser_x"] = roundN(tl.transform.translation.x, 3);
        payload["laser_y"] = roundN(tl.transform.translation.y, 3);
        payload["laser_yaw"] = roundN(quatToYaw(
          tl.transform.rotation.x, tl.transform.rotation.y,
          tl.transform.rotation.z, tl.transform.rotation.w), 3);
        break;
      } catch (...) {
      }
    }

    ws_server_->broadcastText(CH_MAP, payload.dump());
  }
}

void WebNode::onDiagnosticsTimer()
{
  const bool live_mode = ws_server_->hasSubscribers(CH_DIAG_LIVE);
  if (!live_mode && !ws_server_->hasSubscribers(CH_DIAGNOSTICS)) {
    return;
  }
  SystemMetricsSnapshot sys;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    sys = last_sys_metrics_;
  }
  auto snap = diagnostics_->buildSnapshotJson(
    watchdog_->getStatus(),
    sys,
    wifi_manager_->getCachedStatus(),
    ws_server_->clientCount(),
    launch_manager_->currentMode(),
    launch_manager_->activeMap(),
    live_mode);
  ws_server_->broadcastText(CH_DIAGNOSTICS | CH_DIAG_LIVE, snap.dump());
}

void WebNode::onSystemMetricsTimer()
{
  if (!ws_server_->hasSubscribers(CH_SYSTEM | CH_DIAGNOSTICS)) {
    return;
  }

  auto sys = sys_metrics_->sample();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    last_sys_metrics_ = sys;
  }

  if (!ws_server_->hasSubscribers(CH_SYSTEM)) {
    return;
  }

  auto wifi = wifi_manager_->getCachedStatus();
  nlohmann::json j = {
    {"type", "system_status"},
    {"cpu", sys.cpu_percent},
    {"ram", sys.ram_percent},
    {"disk", sys.disk_percent},
    {"cpu_temp_c", sys.cpu_temp_c},
    {"ip", sys.ip_address},
    {"wifi_interface", wifi.interface_name},
    {"wifi_mode", wifi.mode},
    {"ssid", wifi.ssid},
    {"signal", wifi.signal},
    {"tx_speed", sys.tx_kbps},
    {"rx_speed", sys.rx_kbps}
  };
  ws_server_->broadcastText(CH_SYSTEM, j.dump());
}

void WebNode::onWsConnect(ClientId client_id)
{
  RCLCPP_DEBUG(this->get_logger(), "WS client #%lu connected", static_cast<unsigned long>(client_id));
  subs_dirty_.store(true, std::memory_order_relaxed);
  sendInitialState(client_id);
}

void WebNode::onWsDisconnect(ClientId client_id)
{
  subs_dirty_.store(true, std::memory_order_relaxed);
  if (watchdog_->onClientDisconnected(client_id)) {
    RCLCPP_WARN(
      this->get_logger(),
      "Active teleop client #%lu disconnected — immediate stop engaged.",
      static_cast<unsigned long>(client_id));
  }
}

void WebNode::sendInitialState(ClientId client_id)
{
  nlohmann::json welcome = {
    {"type", "welcome"},
    {"client_id", client_id},
    {"deadman_timeout_ms", deadman_timeout_ms_}
  };
  ws_server_->sendText(client_id, welcome.dump());

  nlohmann::json estop = {
    {"type", "estop_status"},
    {"active", watchdog_->isEstopActive()}
  };
  ws_server_->sendText(client_id, estop.dump());

  nlohmann::json mode = {
    {"type", "mode_status"},
    {"mode", launch_manager_->currentMode()},
    {"active_map", launch_manager_->activeMap().empty() ? nlohmann::json(nullptr) : nlohmann::json(launch_manager_->activeMap())},
    {"estop_active", watchdog_->isEstopActive()}
  };
  ws_server_->sendText(client_id, mode.dump());

  double v = 0.0, p = 0.0;
  SystemMetricsSnapshot sys;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    v = battery_voltage_;
    p = battery_percent_;
    sys = last_sys_metrics_;
  }
  ws_server_->sendText(client_id, nlohmann::json{
    {"type", "battery_status"},
    {"voltage", roundN(v, 2)},
    {"percent", roundN(p, 1)}
  }.dump());

  auto wifi = wifi_manager_->getCachedStatus();
  ws_server_->sendText(client_id, nlohmann::json{
    {"type", "system_status"},
    {"cpu", sys.cpu_percent},
    {"ram", sys.ram_percent},
    {"disk", sys.disk_percent},
    {"cpu_temp_c", sys.cpu_temp_c},
    {"ip", sys.ip_address},
    {"wifi_interface", wifi.interface_name},
    {"wifi_mode", wifi.mode},
    {"ssid", wifi.ssid},
    {"signal", wifi.signal},
    {"tx_speed", sys.tx_kbps},
    {"rx_speed", sys.rx_kbps}
  }.dump());
}

nlohmann::json WebNode::buildMapsListJson()
{
  auto maps = map_store_->listMaps();
  nlohmann::json arr = nlohmann::json::array();
  for (const auto & m : maps) {
    arr.push_back({
      {"id", m.id},
      {"name", m.name},
      {"yaml_path", m.yaml_path},
      {"created_at", m.created_at},
      {"is_active", m.is_active ? 1 : 0}
    });
  }
  return nlohmann::json{{"type", "maps_list"}, {"maps", arr}};
}

void WebNode::broadcastMapsList()
{
  ws_server_->broadcastText(CH_MAP | CH_BASIC, buildMapsListJson().dump());
}

void WebNode::broadcastModeStatus(const std::string & message)
{
  const auto active_map = launch_manager_->activeMap();
  nlohmann::json j = {
    {"type", "mode_status"},
    {"mode", launch_manager_->currentMode()},
    {"active_map", active_map.empty() ? nlohmann::json(nullptr) : nlohmann::json(active_map)},
    {"estop_active", watchdog_->isEstopActive()}
  };
  if (!message.empty()) {
    j["message"] = message;
  }
  ws_server_->broadcastText(CH_BASIC | CH_MAP, j.dump());
}

void WebNode::onWsMessage(ClientId client_id, const std::string & raw_msg)
{
  nlohmann::json j;
  try {
    j = nlohmann::json::parse(raw_msg);
  } catch (...) {
    return;
  }
  if (!j.is_object() || !j.contains("type") || !j["type"].is_string()) {
    return;
  }

  const std::string type = j["type"].get<std::string>();

  // 1. Channel subscription
  if (type == "subscribe") {
    uint32_t mask = CH_NONE;
    if (j.contains("channels") && j["channels"].is_array()) {
      for (const auto & c : j["channels"]) {
        if (c.is_string()) {
          mask |= parseChannelName(c.get<std::string>());
        }
      }
    }
    if (mask == CH_NONE) mask = CH_BASIC;
    ws_server_->setClientChannels(client_id, mask);
    subs_dirty_.store(true, std::memory_order_relaxed);

    // Immediately deliver cached map binary frame if subscribing to map channel
    if ((mask & CH_MAP) != 0) {
      std::vector<uint8_t> map_copy;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        map_copy = cached_map_frame_;
      }
      if (!map_copy.empty()) {
        ws_server_->sendBinary(client_id, std::move(map_copy));
      }
    }
    return;
  }

  // 2. Heartbeat / Ping (keeps teleop lease alive + computes RTT on client)
  if (type == "hb" || type == "ping") {
    if (type == "hb") {
      watchdog_->onHeartbeat(client_id);
    }
    nlohmann::json pong = {{"type", "pong"}};
    if (j.contains("t")) {
      pong["t"] = j["t"];
    }
    ws_server_->sendText(client_id, pong.dump());
    return;
  }

  // 3. Teleop command (from /manual or /)
  if (type == "teleop" || type == "teleop_cmd") {
    const double x = j.value("x", 0.0);
    const double z = j.value("z", 0.0);
    const bool accepted = watchdog_->onTeleopCommand(client_id, x, z);
    if (j.contains("t")) {
      ws_server_->sendText(client_id, nlohmann::json{
        {"type", "pong"},
        {"t", j["t"]},
        {"accepted", accepted}
      }.dump());
    } else if (!accepted && !watchdog_->isEstopActive()) {
      ws_server_->sendText(client_id, nlohmann::json{
        {"type", "teleop_rejected"},
        {"message", "Another controller is currently driving"}
      }.dump());
    }
    return;
  }

  if (type == "teleop_stop") {
    watchdog_->onTeleopStop(client_id);
    return;
  }

  // 4. E-Stop
  if (type == "estop_toggle") {
    const bool active = j.value("active", false);
    watchdog_->setEstop(active);
    RCLCPP_INFO(this->get_logger(), "E-Stop set to: %s (by client #%lu)",
      active ? "ACTIVE" : "RELEASED", static_cast<unsigned long>(client_id));
    ws_server_->broadcastText(CH_BASIC | CH_TELEOP | CH_MAP, nlohmann::json{
      {"type", "estop_status"},
      {"active", active}
    }.dump());
    return;
  }

  // 5. Initial Pose (AMCL)
  if (type == "initialpose_cmd") {
    const double x = j.value("x", 0.0);
    const double y = j.value("y", 0.0);
    const double yaw = j.value("yaw", 0.0);

    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.frame_id = "map";
    msg.header.stamp = this->get_clock()->now();
    msg.pose.pose.position.x = x;
    msg.pose.pose.position.y = y;
    msg.pose.pose.orientation.z = std::sin(yaw / 2.0);
    msg.pose.pose.orientation.w = std::cos(yaw / 2.0);
    msg.pose.covariance.fill(0.0);
    msg.pose.covariance[0] = 0.25;
    msg.pose.covariance[7] = 0.25;
    msg.pose.covariance[35] = 0.068;

    initial_pose_pub_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "Published Initial Pose: x=%.2f y=%.2f yaw=%.2f", x, y, yaw);
    return;
  }

  // 6. Nav2 Goal Pose
  if (type == "goal_pose_cmd") {
    const double x = j.value("x", 0.0);
    const double y = j.value("y", 0.0);
    const double yaw = j.value("yaw", 0.0);

    geometry_msgs::msg::PoseStamped msg;
    msg.header.frame_id = "map";
    msg.header.stamp = this->get_clock()->now();
    msg.pose.position.x = x;
    msg.pose.position.y = y;
    msg.pose.orientation.z = std::sin(yaw / 2.0);
    msg.pose.orientation.w = std::cos(yaw / 2.0);

    goal_pose_pub_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "Published Nav Goal: x=%.2f y=%.2f yaw=%.2f", x, y, yaw);
    return;
  }

  // 7. Workflow Mode Switching (runs off the WS I/O thread)
  if (type == "switch_mode") {
    const std::string mode = j.value("mode", "idle");
    const int map_id = j.value("map_id", 0);

    // Clear stale plan overlay immediately
    ws_server_->broadcastText(CH_MAP, nlohmann::json{{"type", "plan_status"}, {"points", nlohmann::json::array()}}.dump());

    std::thread([this, client_id, mode, map_id]() {
      std::string msg;
      if (mode == "mapping") {
        launch_manager_->startMappingMode(msg);
        broadcastModeStatus(msg);
      } else if (mode == "navigation") {
        if (map_id <= 0) {
          ws_server_->sendText(client_id, nlohmann::json{
            {"type", "mode_status"}, {"success", false},
            {"mode", launch_manager_->currentMode()},
            {"message", "Map ID is required for navigation"}
          }.dump());
          return;
        }
        auto rec = map_store_->getMapById(map_id);
        if (!rec.has_value()) {
          ws_server_->sendText(client_id, nlohmann::json{
            {"type", "mode_status"}, {"success", false},
            {"mode", launch_manager_->currentMode()},
            {"message", "Map ID not found in database"}
          }.dump());
          return;
        }
        map_store_->setActiveMap(map_id);
        launch_manager_->startNavigationMode(rec->name, rec->yaml_path, msg);
        broadcastModeStatus(msg);
        broadcastMapsList();
      } else {
        launch_manager_->stopActiveLaunch();
        broadcastModeStatus("System idle (launches stopped)");
      }
    }).detach();
    return;
  }

  if (type == "get_mode_status") {
    broadcastModeStatus();
    return;
  }

  // 8. Map Catalog Management
  if (type == "list_maps") {
    ws_server_->sendText(client_id, buildMapsListJson().dump());
    return;
  }

  if (type == "delete_map") {
    const int map_id = j.value("id", 0);
    if (map_id <= 0) return;
    const bool ok = map_store_->deleteMap(map_id);
    ws_server_->sendText(client_id, nlohmann::json{
      {"type", "delete_map_response"},
      {"success", ok},
      {"message", ok ? "Map deleted successfully" : "Failed to delete map"}
    }.dump());
    if (ok) {
      broadcastMapsList();
    }
    return;
  }

  if (type == "save_map") {
    const std::string name = j.value("name", "");
    if (!isSafeMapName(name)) {
      ws_server_->sendText(client_id, nlohmann::json{
        {"type", "save_map_response"},
        {"success", false},
        {"message", "Map name must be 1-64 chars using letters, numbers, '-' or '_'"}
      }.dump());
      return;
    }

    std::thread([this, client_id, name]() {
      const std::string base_path = (fs::path(map_store_->mapsDir()) / name).string();
      const std::string yaml_path = base_path + ".yaml";
      const std::string pgm_path = base_path + ".pgm";

      RCLCPP_INFO(this->get_logger(), "Saving map '%s' to %s", name.c_str(), base_path.c_str());
      auto res = execArgs({"ros2", "run", "nav2_map_server", "map_saver_cli", "-f", base_path}, 15000);
      std::error_code ec;
      if (res.exit_code == 0 && fs::exists(yaml_path, ec) && !ec) {
        if (map_store_->saveMap(name, yaml_path, pgm_path)) {
          ws_server_->sendText(client_id, nlohmann::json{
            {"type", "save_map_response"},
            {"success", true},
            {"map_name", name},
            {"message", "Map '" + name + "' saved and registered successfully!"}
          }.dump());
          broadcastMapsList();
        } else {
          ws_server_->sendText(client_id, nlohmann::json{
            {"type", "save_map_response"},
            {"success", false},
            {"message", "Map files saved, but failed to write SQLite record"}
          }.dump());
        }
      } else {
        const std::string err = !res.stderr_str.empty() ? res.stderr_str : res.stdout_str;
        RCLCPP_ERROR(this->get_logger(), "Map saver failed: %s", err.c_str());
        ws_server_->sendText(client_id, nlohmann::json{
          {"type", "save_map_response"},
          {"success", false},
          {"message", "Map saver failed: " + (err.empty() ? "unknown error" : err)}
        }.dump());
      }
    }).detach();
    return;
  }

  // 9. Wi-Fi Management (async worker threads, safe execArgs)
  if (type == "wifi_scan") {
    std::thread([this, client_id]() {
      auto nets = wifi_manager_->scanNetworks();
      nlohmann::json arr = nlohmann::json::array();
      for (const auto & n : nets) {
        arr.push_back({{"ssid", n.ssid}, {"signal", n.signal}, {"security", n.security}});
      }
      ws_server_->sendText(client_id, nlohmann::json{
        {"type", "wifi_scan_results"}, {"networks", arr}
      }.dump());
    }).detach();
    return;
  }

  if (type == "wifi_saved_connections") {
    std::thread([this, client_id]() {
      auto saved = wifi_manager_->getSavedConnections();
      nlohmann::json arr = nlohmann::json::array();
      for (const auto & s : saved) {
        arr.push_back({{"name", s.name}, {"uuid", s.uuid}});
      }
      ws_server_->sendText(client_id, nlohmann::json{
        {"type", "wifi_saved_connections_list"}, {"connections", arr}
      }.dump());
    }).detach();
    return;
  }

  if (type == "wifi_connect") {
    const std::string ssid = j.value("ssid", "");
    const std::string password = j.value("password", "");
    std::thread([this, client_id, ssid, password]() {
      std::string msg;
      bool ok = wifi_manager_->connect(ssid, password, msg);
      ws_server_->sendText(client_id, nlohmann::json{
        {"type", "wifi_connect_response"}, {"success", ok}, {"message", msg}
      }.dump());
    }).detach();
    return;
  }

  if (type == "wifi_connect_saved") {
    const std::string uuid = j.value("uuid", "");
    const std::string name = j.value("name", "");
    std::thread([this, client_id, uuid, name]() {
      std::string msg;
      bool ok = wifi_manager_->connectSaved(uuid, name, msg);
      ws_server_->sendText(client_id, nlohmann::json{
        {"type", "wifi_connect_response"}, {"success", ok}, {"message", msg}
      }.dump());
    }).detach();
    return;
  }

  if (type == "wifi_delete_saved") {
    const std::string uuid = j.value("uuid", "");
    const std::string name = j.value("name", "");
    std::thread([this, client_id, uuid, name]() {
      std::string msg;
      bool ok = wifi_manager_->deleteSaved(uuid, name, msg);
      ws_server_->sendText(client_id, nlohmann::json{
        {"type", "wifi_delete_response"}, {"success", ok}, {"message", msg}
      }.dump());
      if (ok) {
        auto saved = wifi_manager_->getSavedConnections();
        nlohmann::json arr = nlohmann::json::array();
        for (const auto & s : saved) {
          arr.push_back({{"name", s.name}, {"uuid", s.uuid}});
        }
        ws_server_->sendText(client_id, nlohmann::json{
          {"type", "wifi_saved_connections_list"}, {"connections", arr}
        }.dump());
      }
    }).detach();
    return;
  }

  if (type == "wifi_set_mode") {
    const std::string mode = j.value("mode", "");
    std::thread([this, client_id, mode]() {
      std::string msg;
      bool ok = wifi_manager_->setMode(mode, msg);
      ws_server_->sendText(client_id, nlohmann::json{
        {"type", "wifi_mode_response"}, {"success", ok}, {"mode", mode}, {"message", msg}
      }.dump());
    }).detach();
    return;
  }
}

}  // namespace hbot_web
