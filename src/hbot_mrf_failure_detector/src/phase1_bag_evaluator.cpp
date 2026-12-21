#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <numeric>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rosbag2_cpp/reader.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#include "hbot_mrf_failure_detector/distance_field.hpp"
#include "hbot_mrf_failure_detector/mrf_failure_detector.hpp"
#include "hbot_mrf_failure_detector/scan_utils.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

double deg2rad(double deg) { return deg * kPi / 180.0; }
double rad2deg(double rad) { return rad * 180.0 / kPi; }

double wrapAngle(double a) {
  return std::atan2(std::sin(a), std::cos(a));
}

double yawFromQuat(double x, double y, double z, double w) {
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

double stampToSec(const builtin_interfaces::msg::Time& t) {
  return static_cast<double>(t.sec) + static_cast<double>(t.nanosec) * 1e-9;
}

struct TimedPose {
  double t = 0.0;
  hbot_mrf::Pose2D pose;
};

struct TimedScan {
  double t = 0.0;
  sensor_msgs::msg::LaserScan msg;
};

struct DetectorConfig {
  std::string name;
  double voxel_size = 0.10;
  hbot_mrf::MRFParams params;
};

struct Perturbation {
  std::string group;
  std::string label;
  int gt_label = 0;  // 0 = aligned/success, 1 = misaligned/failure
  double dx = 0.0;
  double dy = 0.0;
  double dyaw_rad = 0.0;
};

bool interpolatePose(const std::vector<TimedPose>& poses, double t, hbot_mrf::Pose2D& out) {
  if (poses.empty() || t < poses.front().t || t > poses.back().t) {
    return false;
  }
  auto it = std::lower_bound(
    poses.begin(), poses.end(), t,
    [](const TimedPose& tp, double val) { return tp.t < val; });
  if (it == poses.begin()) {
    out = it->pose;
    return true;
  }
  if (it == poses.end()) {
    out = poses.back().pose;
    return true;
  }
  const auto& p1 = *(it - 1);
  const auto& p2 = *it;
  const double dt = p2.t - p1.t;
  if (dt <= 1e-9) {
    out = p1.pose;
    return true;
  }
  const double alpha = (t - p1.t) / dt;
  out.x = p1.pose.x + alpha * (p2.pose.x - p1.pose.x);
  out.y = p1.pose.y + alpha * (p2.pose.y - p1.pose.y);
  out.yaw = wrapAngle(p1.pose.yaw + alpha * wrapAngle(p2.pose.yaw - p1.pose.yaw));
  return true;
}

double percentile(std::vector<double> vals, double q) {
  if (vals.empty()) {
    return 0.0;
  }
  std::sort(vals.begin(), vals.end());
  const double pos = q * static_cast<double>(vals.size() - 1);
  const size_t lo = static_cast<size_t>(std::floor(pos));
  const size_t hi = static_cast<size_t>(std::ceil(pos));
  const double frac = pos - static_cast<double>(lo);
  return vals[lo] + frac * (vals[hi] - vals[lo]);
}

std::string jsonEscape(const std::string& s) {
  std::ostringstream oss;
  for (char c : s) {
    if (c == '"' || c == '\\') {
      oss << '\\' << c;
    } else {
      oss << c;
    }
  }
  return oss.str();
}

void dumpSampleScanJson(
  std::ostream& os,
  int scan_idx,
  const hbot_mrf::Pose2D& gt_pose,
  const std::string& case_name,
  const hbot_mrf::Pose2D& eval_pose,
  const std::vector<hbot_mrf::Point2D>& map_pts,
  const std::vector<double>& residuals,
  const hbot_mrf::DetectionResult& det) {
  os << "    {\n";
  os << "      \"scan_idx\": " << scan_idx << ",\n";
  os << "      \"case\": \"" << jsonEscape(case_name) << "\",\n";
  os << "      \"gt_pose\": [" << gt_pose.x << ", " << gt_pose.y << ", " << gt_pose.yaw << "],\n";
  os << "      \"eval_pose\": [" << eval_pose.x << ", " << eval_pose.y << ", " << eval_pose.yaw << "],\n";
  os << "      \"failure_prob\": " << det.failure_probability << ",\n";
  os << "      \"expected_mis_ratio\": " << det.expected_mis_ratio << ",\n";
  os << "      \"expected_unk_ratio\": " << det.expected_unk_ratio << ",\n";
  os << "      \"mean_residual\": " << det.mean_residual << ",\n";
  os << "      \"points\": [";
  for (size_t i = 0; i < det.used_indices.size(); ++i) {
    const int idx = det.used_indices[i];
    if (i > 0) {
      os << ",";
    }
    os << "[" << map_pts[idx].x << "," << map_pts[idx].y << ","
       << residuals[idx] << "," << det.classes[i] << "]";
  }
  os << "]\n";
  os << "    }";
}

}  // namespace

int main(int argc, char** argv) {
  std::string bag_path;
  std::string map_yaml;
  std::string out_dir = "eval/mrf_fclv_phase1";
  double laser_x = 0.0425;
  double laser_y = 0.0;
  double laser_yaw = 0.0;
  int scan_stride = 1;
  uint32_t seed = 20261221;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto next_val = [&](const std::string& name) -> std::string {
      if (i + 1 >= argc) {
        std::cerr << "Missing value for " << name << std::endl;
        std::exit(2);
      }
      return argv[++i];
    };
    if (arg == "--bag") {
      bag_path = next_val(arg);
    } else if (arg == "--map") {
      map_yaml = next_val(arg);
    } else if (arg == "--out") {
      out_dir = next_val(arg);
    } else if (arg == "--laser-x") {
      laser_x = std::stod(next_val(arg));
    } else if (arg == "--laser-y") {
      laser_y = std::stod(next_val(arg));
    } else if (arg == "--laser-yaw") {
      laser_yaw = std::stod(next_val(arg));
    } else if (arg == "--scan-stride") {
      scan_stride = std::max(1, std::stoi(next_val(arg)));
    } else if (arg == "--seed") {
      seed = static_cast<uint32_t>(std::stoul(next_val(arg)));
    } else if (arg == "--help" || arg == "-h") {
      std::cout << "Usage: phase1_bag_evaluator --bag <dir> --map <yaml> [--out <dir>] "
                   "[--laser-x 0.0425] [--laser-y 0.0] [--laser-yaw 0.0] [--scan-stride 1]\n";
      return 0;
    } else {
      std::cerr << "Unknown argument: " << arg << std::endl;
      return 2;
    }
  }

  if (bag_path.empty() || map_yaml.empty()) {
    std::cerr << "Both --bag and --map are required." << std::endl;
    return 2;
  }

  std::filesystem::create_directories(out_dir);

  hbot_mrf::DistanceField df;
  if (!df.loadFromYaml(map_yaml)) {
    return 1;
  }
  const auto& meta = df.metadata();
  std::cout << "Loaded GT map: " << meta.width << "x" << meta.height
            << " res=" << meta.resolution << " origin=(" << meta.origin_x
            << ", " << meta.origin_y << ")" << std::endl;

  // Read /scan and /ground_truth/odom from rosbag2
  rosbag2_cpp::Reader reader;
  reader.open(bag_path);

  rclcpp::Serialization<sensor_msgs::msg::LaserScan> scan_ser;
  rclcpp::Serialization<nav_msgs::msg::Odometry> odom_ser;

  std::vector<TimedPose> gt_poses;
  std::vector<TimedScan> scans;

  while (reader.has_next()) {
    auto bag_msg = reader.read_next();
    if (bag_msg->topic_name == "/ground_truth/odom") {
      rclcpp::SerializedMessage sm(*bag_msg->serialized_data);
      nav_msgs::msg::Odometry odom;
      odom_ser.deserialize_message(&sm, &odom);
      const auto& p = odom.pose.pose.position;
      const auto& q = odom.pose.pose.orientation;
      gt_poses.push_back({stampToSec(odom.header.stamp), {p.x, p.y, yawFromQuat(q.x, q.y, q.z, q.w)}});
    } else if (bag_msg->topic_name == "/scan") {
      rclcpp::SerializedMessage sm(*bag_msg->serialized_data);
      sensor_msgs::msg::LaserScan scan;
      scan_ser.deserialize_message(&sm, &scan);
      scans.push_back({stampToSec(scan.header.stamp), std::move(scan)});
    }
  }

  std::sort(gt_poses.begin(), gt_poses.end(), [](const TimedPose& a, const TimedPose& b) {
    return a.t < b.t;
  });
  std::sort(scans.begin(), scans.end(), [](const TimedScan& a, const TimedScan& b) {
    return a.t < b.t;
  });

  std::cout << "Bag loaded: " << scans.size() << " /scan msgs, "
            << gt_poses.size() << " /ground_truth/odom msgs" << std::endl;

  // Sync scans with interpolated GT pose and apply stride
  struct SyncedScan {
    int scan_idx = 0;
    double t = 0.0;
    hbot_mrf::Pose2D gt_pose;
    std::vector<hbot_mrf::Point2D> base_pts;
  };
  std::vector<SyncedScan> synced;
  for (size_t i = 0; i < scans.size(); ++i) {
    if (static_cast<int>(i) % scan_stride != 0) {
      continue;
    }
    hbot_mrf::Pose2D pose;
    if (!interpolatePose(gt_poses, scans[i].t, pose)) {
      continue;
    }
    auto base_pts = hbot_mrf::laserScanToBasePoints(
      scans[i].msg.ranges,
      scans[i].msg.angle_min,
      scans[i].msg.angle_increment,
      scans[i].msg.range_min,
      scans[i].msg.range_max,
      laser_x, laser_y, laser_yaw);
    if (base_pts.size() < 20) {
      continue;
    }
    synced.push_back({static_cast<int>(i), scans[i].t, pose, std::move(base_pts)});
  }

  std::cout << "Synced scans (stride=" << scan_stride << "): " << synced.size() << std::endl;
  if (synced.empty()) {
    std::cerr << "No synchronized scans found!" << std::endl;
    return 1;
  }

  // Zero-perturbation alignment sanity check
  std::vector<double> all_zero_residuals;
  std::vector<double> scan_zero_means;
  scan_zero_means.reserve(synced.size());
  for (const auto& sc : synced) {
    const auto map_pts = hbot_mrf::transformPoints(sc.base_pts, sc.gt_pose);
    const auto res = hbot_mrf::computeResiduals(map_pts, df, 0.60);
    const double m = std::accumulate(res.begin(), res.end(), 0.0) / static_cast<double>(res.size());
    scan_zero_means.push_back(m);
    all_zero_residuals.insert(all_zero_residuals.end(), res.begin(), res.end());
  }
  const double global_mean =
    std::accumulate(all_zero_residuals.begin(), all_zero_residuals.end(), 0.0) /
    static_cast<double>(all_zero_residuals.size());
  const double global_median = percentile(all_zero_residuals, 0.50);
  const double global_p95 = percentile(all_zero_residuals, 0.95);
  std::cout << std::fixed << std::setprecision(4)
            << "Alignment sanity check (zero perturbation, raw points): "
            << "mean=" << global_mean << " m, median=" << global_median
            << " m, p95=" << global_p95 << " m" << std::endl;

  // Define detector configurations
  auto make_base_params = [&]() {
    hbot_mrf::MRFParams p;
    p.nd_mean = 0.0;
    p.nd_var = 0.075 * 0.075;
    p.ed_lambda = 10.1;
    p.max_residual_error = 0.60;
    p.residual_error_reso = 0.05;
    p.min_valid_residual_errors = 10;
    p.max_residual_errors = 200;
    p.max_lbp_iterations = 1000;
    p.sampling_num = 1000;
    p.misalignment_ratio_threshold = 0.10;
    p.unknown_ratio_threshold = 0.70;
    p.failure_prob_threshold = 0.50;
    p.use_fclv = true;
    p.rng_seed = 42;
    return p;
  };

  std::vector<DetectorConfig> configs;
  {
    DetectorConfig c{"mrf_paper2019_mis_only", 0.10, make_base_params()};
    c.params.unknown_ratio_threshold = 1.01;  // Pure RA-L 2019 MIS-only rule
    configs.push_back(c);
  }
  {
    DetectorConfig c{"mrf_paper2019_als", 0.10, make_base_params()};
    c.params.unknown_ratio_threshold = 0.70;
    configs.push_back(c);
  }
  {
    DetectorConfig c{"mrf_als_default", 0.10, make_base_params()};
    c.params.nd_var = 0.04;      // sigma = 0.20 m
    c.params.ed_lambda = 4.0;
    c.params.max_residual_error = 1.00;
    c.params.unknown_ratio_threshold = 0.70;
    configs.push_back(c);
  }
  {
    DetectorConfig c{"baseline_no_fclv", 0.10, make_base_params()};
    c.params.use_fclv = false;
    c.params.unknown_ratio_threshold = 0.70;
    configs.push_back(c);
  }
  {
    DetectorConfig c{"ablation_sigma_005", 0.10, make_base_params()};
    c.params.nd_var = 0.05 * 0.05;
    c.params.unknown_ratio_threshold = 0.70;
    configs.push_back(c);
  }
  {
    DetectorConfig c{"ablation_sigma_010", 0.10, make_base_params()};
    c.params.nd_var = 0.10 * 0.10;
    c.params.unknown_ratio_threshold = 0.70;
    configs.push_back(c);
  }
  {
    DetectorConfig c{"ablation_voxel_005", 0.05, make_base_params()};
    c.params.unknown_ratio_threshold = 0.70;
    configs.push_back(c);
  }

  // Generate deterministic perturbations per scan
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> angle_dist(-kPi, kPi);
  std::uniform_real_distribution<double> jitter_r_dist(0.01, 0.04);
  std::uniform_real_distribution<double> jitter_yaw_dist(-2.0, 2.0);

  const std::vector<double> trans_levels = {0.10, 0.15, 0.20, 0.30, 0.50, 1.00, 2.00, 5.00};
  const std::vector<double> rot_levels_deg = {5.0, 10.0, 15.0, 30.0, 45.0};
  const std::vector<std::pair<double, double>> combined_levels = {
    {0.15, 5.0}, {0.20, 10.0}, {0.30, 15.0}
  };
  const std::vector<double> partial_levels = {0.15, 0.20, 0.30, 0.50};

  std::vector<std::vector<Perturbation>> scan_perts(synced.size());
  for (size_t si = 0; si < synced.size(); ++si) {
    auto& pv = scan_perts[si];
    // 1. Aligned zero
    pv.push_back({"aligned_zero", "zero", 0, 0.0, 0.0, 0.0});
    // 2. Aligned jitter (3 samples)
    for (int j = 0; j < 3; ++j) {
      const double r = jitter_r_dist(rng);
      const double th = angle_dist(rng);
      const double dyaw = deg2rad(jitter_yaw_dist(rng));
      pv.push_back({"aligned_jitter", "jitter_" + std::to_string(j + 1), 0,
                    r * std::cos(th), r * std::sin(th), dyaw});
    }
    // 3. Translation sweep (consistent random direction per scan)
    const double dir = angle_dist(rng);
    for (double d : trans_levels) {
      std::ostringstream lbl;
      lbl << std::fixed << std::setprecision(2) << "t_" << d << "m";
      pv.push_back({"trans_sweep", lbl.str(), 1, d * std::cos(dir), d * std::sin(dir), 0.0});
    }
    // 4. Rotation sweep (alternating sign)
    const double sign = (si % 2 == 0) ? 1.0 : -1.0;
    for (double deg : rot_levels_deg) {
      std::ostringstream lbl;
      lbl << std::fixed << std::setprecision(0) << "r_" << deg << "deg";
      pv.push_back({"rot_sweep", lbl.str(), 1, 0.0, 0.0, sign * deg2rad(deg)});
    }
    // 5. Combined translation + rotation
    const double cdir = angle_dist(rng);
    for (const auto& [d, deg] : combined_levels) {
      std::ostringstream lbl;
      lbl << std::fixed << std::setprecision(2) << "c_" << d << "m_"
          << std::setprecision(0) << deg << "deg";
      pv.push_back({"combined", lbl.str(), 1, d * std::cos(cdir), d * std::sin(cdir),
                    sign * deg2rad(deg)});
    }
    // 6. Partial overlap along robot heading
    const double hsign = (si % 2 == 0) ? 1.0 : -1.0;
    const double hyaw = synced[si].gt_pose.yaw;
    for (double d : partial_levels) {
      std::ostringstream lbl;
      lbl << std::fixed << std::setprecision(2) << "par_" << d << "m";
      pv.push_back({"partial_overlap", lbl.str(), 1,
                    hsign * d * std::cos(hyaw), hsign * d * std::sin(hyaw), 0.0});
    }
  }

  // Open CSV output
  const std::string csv_path = out_dir + "/phase1_results.csv";
  std::ofstream csv(csv_path);
  if (!csv) {
    std::cerr << "Failed to open CSV output: " << csv_path << std::endl;
    return 1;
  }
  csv << "config,scan_idx,scan_time_s,scenario_group,perturbation_label,gt_label,"
      << "dx,dy,dyaw_deg,trans_err_m,rot_err_deg,failure_prob,is_failed,"
      << "expected_mis_ratio,expected_unk_ratio,mean_residual,median_residual,"
      << "num_points,lbp_iters,compute_time_ms\n";
  csv << std::fixed << std::setprecision(6);

  // Sample scans for visualization JSON (20%, 50%, 80% of patrol)
  const std::vector<size_t> sample_indices = {
    synced.size() * 20 / 100,
    synced.size() * 50 / 100,
    synced.size() * 80 / 100
  };
  std::vector<double> zero_residuals_sample;
  std::vector<double> shift020_residuals_sample;

  const std::string json_path = out_dir + "/trajectory_and_sample_scans.json";
  std::ofstream json_out(json_path);
  json_out << std::fixed << std::setprecision(5);
  json_out << "{\n";
  json_out << "  \"alignment_stats\": {\n";
  json_out << "    \"num_scans\": " << synced.size() << ",\n";
  json_out << "    \"raw_mean_m\": " << global_mean << ",\n";
  json_out << "    \"raw_median_m\": " << global_median << ",\n";
  json_out << "    \"raw_p95_m\": " << global_p95 << "\n";
  json_out << "  },\n";
  json_out << "  \"trajectory\": [";
  for (size_t i = 0; i < synced.size(); ++i) {
    if (i > 0) {
      json_out << ",";
    }
    json_out << "[" << synced[i].gt_pose.x << "," << synced[i].gt_pose.y << ","
             << synced[i].gt_pose.yaw << "]";
  }
  json_out << "],\n";
  json_out << "  \"sample_scans\": [\n";
  bool first_sample_json = true;

  // Evaluate all configs
  for (const auto& cfg : configs) {
    hbot_mrf::MRFFailureDetector detector(cfg.params);
    int zero_fp = 0;
    int zero_total = 0;
    double sum_ms = 0.0;
    int total_evals = 0;

    for (size_t si = 0; si < synced.size(); ++si) {
      const auto& sc = synced[si];
      const bool is_vis_cfg = (cfg.name == "mrf_paper2019_als");
      const bool is_sample_scan =
        is_vis_cfg && (std::find(sample_indices.begin(), sample_indices.end(), si) != sample_indices.end());

      for (const auto& pt : scan_perts[si]) {
        const hbot_mrf::Pose2D eval_pose{
          sc.gt_pose.x + pt.dx,
          sc.gt_pose.y + pt.dy,
          wrapAngle(sc.gt_pose.yaw + pt.dyaw_rad)
        };
        const auto map_pts_raw = hbot_mrf::transformPoints(sc.base_pts, eval_pose);
        const auto map_pts = hbot_mrf::voxelGridDownsample(map_pts_raw, cfg.voxel_size);
        const auto residuals = hbot_mrf::computeResiduals(
          map_pts, df, cfg.params.max_residual_error);

        const auto det = detector.detect(residuals);
        if (!det.valid) {
          continue;
        }

        const double trans_err = std::hypot(pt.dx, pt.dy);
        const double rot_err_deg = std::abs(rad2deg(pt.dyaw_rad));

        csv << cfg.name << "," << sc.scan_idx << "," << sc.t << ","
            << pt.group << "," << pt.label << "," << pt.gt_label << ","
            << pt.dx << "," << pt.dy << "," << rad2deg(pt.dyaw_rad) << ","
            << trans_err << "," << rot_err_deg << ","
            << det.failure_probability << "," << (det.is_failed ? 1 : 0) << ","
            << det.expected_mis_ratio << "," << det.expected_unk_ratio << ","
            << det.mean_residual << "," << det.median_residual << ","
            << det.num_used_points << "," << det.lbp_iterations_run << ","
            << det.compute_time_ms << "\n";

        sum_ms += det.compute_time_ms;
        ++total_evals;

        if (pt.group == "aligned_zero") {
          ++zero_total;
          if (det.is_failed) {
            ++zero_fp;
          }
          if (is_vis_cfg) {
            zero_residuals_sample.insert(
              zero_residuals_sample.end(), residuals.begin(), residuals.end());
          }
        }
        if (is_vis_cfg && pt.label == "t_0.20m") {
          shift020_residuals_sample.insert(
            shift020_residuals_sample.end(), residuals.begin(), residuals.end());
        }

        if (is_sample_scan &&
            (pt.label == "zero" || pt.label == "t_0.20m" || pt.label == "r_15deg")) {
          if (!first_sample_json) {
            json_out << ",\n";
          }
          first_sample_json = false;
          dumpSampleScanJson(
            json_out, sc.scan_idx, sc.gt_pose, pt.label, eval_pose, map_pts, residuals, det);
        }
      }
    }

    const double zero_fpr = (zero_total > 0) ? (100.0 * zero_fp / zero_total) : 0.0;
    const double mean_ms = (total_evals > 0) ? (sum_ms / total_evals) : 0.0;
    std::cout << std::fixed << std::setprecision(3)
              << "Config [" << cfg.name << "]: evals=" << total_evals
              << ", aligned_zero_FPR=" << zero_fpr << "%"
              << ", mean_time=" << mean_ms << " ms/scan" << std::endl;
  }

  // Write residual histograms (0.00 to 0.60 in 30 bins of 0.02 m) for Fig 1
  auto write_hist = [&](const std::string& key, const std::vector<double>& vals) {
    constexpr int kBins = 30;
    std::vector<int> bins(kBins, 0);
    for (double v : vals) {
      int b = static_cast<int>(std::floor(v / 0.02));
      if (b < 0) b = 0;
      if (b >= kBins) b = kBins - 1;
      bins[b]++;
    }
    json_out << "  \"" << key << "\": [";
    for (int b = 0; b < kBins; ++b) {
      if (b > 0) json_out << ",";
      json_out << bins[b];
    }
    json_out << "]";
  };

  json_out << "\n  ],\n";
  write_hist("hist_zero_residuals", zero_residuals_sample);
  json_out << ",\n";
  write_hist("hist_shift020_residuals", shift020_residuals_sample);
  json_out << "\n}\n";

  std::cout << "Saved CSV: " << csv_path << std::endl;
  std::cout << "Saved JSON: " << json_path << std::endl;
  return 0;
}
