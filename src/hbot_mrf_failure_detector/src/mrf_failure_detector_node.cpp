#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "tf2/utils.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

#include "hbot_mrf_failure_detector/distance_field.hpp"
#include "hbot_mrf_failure_detector/mrf_failure_detector.hpp"
#include "hbot_mrf_failure_detector/scan_utils.hpp"
#include "hbot_mrf_failure_detector/temporal_reliability_filter.hpp"

namespace hbot_mrf {

namespace {

double yawFromQuat(double x, double y, double z, double w) {
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

}  // namespace

class MRFFailureDetectorNode : public rclcpp::Node {
public:
  MRFFailureDetectorNode()
  : Node("mrf_failure_detector_node"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_) {
    laser_x_ = declare_parameter<double>("laser_x", 0.0425);
    laser_y_ = declare_parameter<double>("laser_y", 0.0);
    laser_yaw_ = declare_parameter<double>("laser_yaw", 0.0);
    voxel_size_ = declare_parameter<double>("voxel_size", 0.10);

    MRFParams p;
    p.nd_mean = declare_parameter<double>("normal_distribution_mean", 0.0);
    const double nd_stddev = declare_parameter<double>("normal_distribution_stddev", 0.075);
    p.nd_var = nd_stddev * nd_stddev;
    p.ed_lambda = declare_parameter<double>("exponential_distribution_lambda", 10.1);
    p.max_residual_error = declare_parameter<double>("max_residual_error", 0.60);
    p.residual_error_reso = declare_parameter<double>("residual_error_resolution", 0.05);
    p.min_valid_residual_errors = declare_parameter<int>("min_valid_residual_errors", 10);
    p.max_residual_errors = declare_parameter<int>("max_residual_errors", 200);
    p.max_lbp_iterations = declare_parameter<int>("max_lbp_iterations", 1000);
    p.sampling_num = declare_parameter<int>("sampling_num", 1000);
    p.misalignment_ratio_threshold =
      declare_parameter<double>("misalignment_ratio_threshold", 0.10);
    p.unknown_ratio_threshold = declare_parameter<double>("unknown_ratio_threshold", 0.70);
    p.failure_prob_threshold = declare_parameter<double>("failure_prob_threshold", 0.50);
    p.use_fclv = declare_parameter<bool>("use_fclv", true);
    p.rng_seed = static_cast<uint32_t>(declare_parameter<int>("rng_seed", 42));
    const auto tm_vec = declare_parameter<std::vector<double>>(
      "transition_prob_mat",
      std::vector<double>{0.8, 0.0, 0.2, 0.0, 0.8, 0.2, 0.2, 0.2, 0.2});
    if (tm_vec.size() == 9) {
      for (size_t i = 0; i < 9; ++i) {
        p.transition_prob_mat[i] = tm_vec[i];
      }
    } else {
      RCLCPP_WARN(
        get_logger(), "transition_prob_mat must have 9 entries (got %zu); using default.",
        tm_vec.size());
    }
    detector_.setParams(p);

    TemporalFilterParams tfp;
    tfp.initial_reliability = declare_parameter<double>("temporal_initial_reliability", 0.95);
    tfp.base_decay = declare_parameter<double>("temporal_base_decay", 0.01);
    tfp.dist_decay_rate = declare_parameter<double>("temporal_dist_decay_rate", 0.05);
    tfp.yaw_decay_rate = declare_parameter<double>("temporal_yaw_decay_rate", 0.05);
    tfp.recovery_prob = declare_parameter<double>("temporal_recovery_prob", 0.02);
    tfp.sensor_tpr = declare_parameter<double>("temporal_sensor_tpr", 0.85);
    tfp.sensor_fpr = declare_parameter<double>("temporal_sensor_fpr", 0.15);
    tfp.fail_threshold = declare_parameter<double>("temporal_fail_threshold", 0.30);
    tfp.recover_threshold = declare_parameter<double>("temporal_recover_threshold", 0.70);
    temporal_filter_.setParams(tfp);

    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    use_pose_topic_ = declare_parameter<bool>("use_pose_topic", false);
    const auto pose_topic = declare_parameter<std::string>("pose_topic", "/eval/pose");
    const auto scan_topic = declare_parameter<std::string>("scan_topic", "/scan");
    const auto map_topic = declare_parameter<std::string>("map_topic", "/map");
    const auto map_yaml_file = declare_parameter<std::string>("map_yaml_file", "");

    if (!map_yaml_file.empty()) {
      if (df_.loadFromYaml(map_yaml_file)) {
        RCLCPP_INFO(
          get_logger(), "Preloaded distance field from YAML '%s' (%dx%d, res=%.3f)",
          map_yaml_file.c_str(), df_.metadata().width, df_.metadata().height,
          df_.metadata().resolution);
      } else {
        RCLCPP_WARN(get_logger(), "Failed to preload map YAML '%s'; waiting for %s",
          map_yaml_file.c_str(), map_topic.c_str());
      }
    }

    auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic, map_qos,
      std::bind(&MRFFailureDetectorNode::onMap, this, std::placeholders::_1));

    if (use_pose_topic_) {
      pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        pose_topic, 10,
        std::bind(&MRFFailureDetectorNode::onPose, this, std::placeholders::_1));
    }

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, rclcpp::SensorDataQoS(),
      std::bind(&MRFFailureDetectorNode::onScan, this, std::placeholders::_1));

    failure_prob_pub_ = create_publisher<std_msgs::msg::Float32>("/mrf/failure_prob", 10);
    is_failed_pub_ = create_publisher<std_msgs::msg::Bool>("/mrf/is_failed", 10);
    mis_ratio_pub_ = create_publisher<std_msgs::msg::Float32>("/mrf/misalignment_ratio", 10);
    mean_residual_pub_ = create_publisher<std_msgs::msg::Float32>("/mrf/mean_residual", 10);
    reliability_pub_ = create_publisher<std_msgs::msg::Float32>("/mrf/reliability", 10);
    temporal_is_failed_pub_ = create_publisher<std_msgs::msg::Bool>("/mrf/temporal_is_failed", 10);
    marker_pub_ =
      create_publisher<visualization_msgs::msg::MarkerArray>("/mrf/classified_points", 10);

    RCLCPP_INFO(
      get_logger(),
      "MRF-FCLV Failure Detector node started (use_fclv=%s, sigma=%.3f, lambda=%.2f, emax=%.2f, voxel=%.2f)",
      p.use_fclv ? "true" : "false", nd_stddev, p.ed_lambda, p.max_residual_error, voxel_size_);
  }

private:
  void onMap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
    df_.loadFromGrid(
      static_cast<int>(msg->info.width),
      static_cast<int>(msg->info.height),
      msg->info.resolution,
      msg->info.origin.position.x,
      msg->info.origin.position.y,
      msg->data,
      65);
    map_frame_ = msg->header.frame_id.empty() ? map_frame_ : msg->header.frame_id;
    RCLCPP_INFO(
      get_logger(), "Loaded distance field from /map (%ux%u, res=%.3f)",
      msg->info.width, msg->info.height, msg->info.resolution);
  }

  void onPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    const auto& p = msg->pose.position;
    const auto& q = msg->pose.orientation;
    latest_pose_ = {p.x, p.y, yawFromQuat(q.x, q.y, q.z, q.w)};
    has_pose_ = true;
  }

  bool getCurrentPose(const builtin_interfaces::msg::Time& stamp, Pose2D& pose_out) {
    if (use_pose_topic_) {
      if (!has_pose_) {
        return false;
      }
      pose_out = latest_pose_;
      return true;
    }

    try {
      const auto tf = tf_buffer_.lookupTransform(
        map_frame_, base_frame_, rclcpp::Time(stamp), rclcpp::Duration::from_seconds(0.05));
      const auto& t = tf.transform.translation;
      const auto& q = tf.transform.rotation;
      pose_out = {t.x, t.y, yawFromQuat(q.x, q.y, q.z, q.w)};
      return true;
    } catch (const tf2::ExtrapolationException&) {
      try {
        const auto tf = tf_buffer_.lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
        const auto& t = tf.transform.translation;
        const auto& q = tf.transform.rotation;
        pose_out = {t.x, t.y, yawFromQuat(q.x, q.y, q.z, q.w)};
        return true;
      } catch (const tf2::TransformException&) {
        return false;
      }
    } catch (const tf2::TransformException&) {
      return false;
    }
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    if (!df_.isReady()) {
      return;
    }
    Pose2D pose;
    if (!getCurrentPose(msg->header.stamp, pose)) {
      return;
    }

    const auto base_pts = laserScanToBasePoints(
      msg->ranges, msg->angle_min, msg->angle_increment,
      msg->range_min, msg->range_max, laser_x_, laser_y_, laser_yaw_);
    const auto map_pts_raw = transformPoints(base_pts, pose);
    const auto map_pts = voxelGridDownsample(map_pts_raw, voxel_size_);
    const auto residuals = computeResiduals(map_pts, df_, detector_.params().max_residual_error);
    const auto res = detector_.detect(residuals);
    if (!res.valid) {
      return;
    }

    double delta_dist = 0.0;
    double delta_yaw = 0.0;
    if (has_prev_pose_) {
      delta_dist = std::hypot(pose.x - prev_pose_.x, pose.y - prev_pose_.y);
      delta_yaw = std::atan2(std::sin(pose.yaw - prev_pose_.yaw), std::cos(pose.yaw - prev_pose_.yaw));
    }
    prev_pose_ = pose;
    has_prev_pose_ = true;

    const auto t_state = temporal_filter_.update(res.failure_probability, delta_dist, delta_yaw);

    std_msgs::msg::Float32 fp_msg;
    fp_msg.data = static_cast<float>(res.failure_probability);
    failure_prob_pub_->publish(fp_msg);

    std_msgs::msg::Bool fail_msg;
    fail_msg.data = res.is_failed;
    is_failed_pub_->publish(fail_msg);

    std_msgs::msg::Float32 mis_msg;
    mis_msg.data = static_cast<float>(res.expected_mis_ratio);
    mis_ratio_pub_->publish(mis_msg);

    std_msgs::msg::Float32 mr_msg;
    mr_msg.data = static_cast<float>(res.mean_residual);
    mean_residual_pub_->publish(mr_msg);

    std_msgs::msg::Float32 rel_msg;
    rel_msg.data = static_cast<float>(t_state.reliability);
    reliability_pub_->publish(rel_msg);

    std_msgs::msg::Bool tfail_msg;
    tfail_msg.data = t_state.is_failed;
    temporal_is_failed_pub_->publish(tfail_msg);

    publishMarkers(msg->header.stamp, pose, map_pts, res, t_state);
  }

  void publishMarkers(
    const builtin_interfaces::msg::Time& stamp,
    const Pose2D& pose,
    const std::vector<Point2D>& map_pts,
    const DetectionResult& res,
    const TemporalFilterState& t_state) {
    visualization_msgs::msg::MarkerArray ma;
    const char* ns_names[3] = {"aligned", "misaligned", "unknown"};
    const float colors[3][3] = {
      {0.1f, 0.9f, 0.1f},  // green
      {0.95f, 0.15f, 0.15f},  // red
      {0.95f, 0.85f, 0.1f}  // yellow
    };

    for (int c = 0; c < 3; ++c) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = map_frame_;
      m.header.stamp = stamp;
      m.ns = ns_names[c];
      m.id = c;
      m.type = visualization_msgs::msg::Marker::POINTS;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.scale.x = 0.06;
      m.scale.y = 0.06;
      m.color.a = 0.95f;
      m.color.r = colors[c][0];
      m.color.g = colors[c][1];
      m.color.b = colors[c][2];
      ma.markers.push_back(m);
    }

    for (size_t i = 0; i < res.used_indices.size(); ++i) {
      const int pt_idx = res.used_indices[i];
      const int cls = res.classes[i];
      if (cls < 0 || cls > 2 || pt_idx < 0 || pt_idx >= static_cast<int>(map_pts.size())) {
        continue;
      }
      geometry_msgs::msg::Point gp;
      gp.x = map_pts[pt_idx].x;
      gp.y = map_pts[pt_idx].y;
      gp.z = 0.14;
      ma.markers[cls].points.push_back(gp);
    }

    {
      visualization_msgs::msg::Marker txt;
      txt.header.frame_id = map_frame_;
      txt.header.stamp = stamp;
      txt.ns = "status";
      txt.id = 100;
      txt.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      txt.action = visualization_msgs::msg::Marker::ADD;
      txt.pose.position.x = pose.x;
      txt.pose.position.y = pose.y;
      txt.pose.position.z = 0.65;
      txt.scale.z = 0.22;
      txt.color.a = 1.0f;
      if (t_state.is_failed) {
        txt.color.r = 0.95f; txt.color.g = 0.15f; txt.color.b = 0.15f;
      } else {
        txt.color.r = 0.1f; txt.color.g = 0.9f; txt.color.b = 0.1f;
      }
      char buf[128];
      std::snprintf(
        buf, sizeof(buf), "r_t=%.2f | p_fail=%.2f | %s",
        t_state.reliability, res.failure_probability, t_state.is_failed ? "FAILED" : "OK");
      txt.text = buf;
      ma.markers.push_back(txt);
    }

    marker_pub_->publish(ma);
  }

  double laser_x_ = 0.0425;
  double laser_y_ = 0.0;
  double laser_yaw_ = 0.0;
  double voxel_size_ = 0.10;
  std::string map_frame_;
  std::string base_frame_;
  bool use_pose_topic_ = false;
  bool has_pose_ = false;
  bool has_prev_pose_ = false;
  Pose2D latest_pose_;
  Pose2D prev_pose_;

  DistanceField df_;
  MRFFailureDetector detector_;
  TemporalReliabilityFilter temporal_filter_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr failure_prob_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr is_failed_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr mis_ratio_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr mean_residual_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr reliability_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr temporal_is_failed_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

}  // namespace hbot_mrf

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hbot_mrf::MRFFailureDetectorNode>());
  rclcpp::shutdown();
  return 0;
}
