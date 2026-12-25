#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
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
#include "hbot_mrf_failure_detector/temporal_reliability_filter.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

double deg2rad(double deg) { return deg * kPi / 180.0; }
double wrapAngle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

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

struct RawScan {
  int scan_idx = 0;
  double t = 0.0;
  hbot_mrf::Pose2D gt_pose;
  sensor_msgs::msg::LaserScan msg;
  std::vector<hbot_mrf::Point2D> base_pts;
};

struct DetectorConfig {
  std::string name;
  double voxel_size = 0.10;
  hbot_mrf::MRFParams params;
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

std::vector<RawScan> loadSyncedBag(
  const std::string& bag_path,
  double laser_x,
  double laser_y,
  double laser_yaw,
  int scan_stride) {
  rosbag2_cpp::Reader reader;
  reader.open(bag_path);

  rclcpp::Serialization<sensor_msgs::msg::LaserScan> scan_ser;
  rclcpp::Serialization<nav_msgs::msg::Odometry> odom_ser;

  std::vector<TimedPose> gt_poses;
  std::vector<std::pair<double, sensor_msgs::msg::LaserScan>> scans;

  while (reader.has_next()) {
    auto bag_msg = reader.read_next();
    if (bag_msg->topic_name == "/ground_truth/odom") {
      rclcpp::SerializedMessage sm(*bag_msg->serialized_data);
      nav_msgs::msg::Odometry odom;
      odom_ser.deserialize_message(&sm, &odom);
      const auto& p = odom.pose.pose.position;
      const auto& q = odom.pose.pose.orientation;
      gt_poses.push_back(
        {stampToSec(odom.header.stamp), {p.x, p.y, yawFromQuat(q.x, q.y, q.z, q.w)}});
    } else if (bag_msg->topic_name == "/scan") {
      rclcpp::SerializedMessage sm(*bag_msg->serialized_data);
      sensor_msgs::msg::LaserScan scan;
      scan_ser.deserialize_message(&sm, &scan);
      scans.emplace_back(stampToSec(scan.header.stamp), std::move(scan));
    }
  }

  std::sort(gt_poses.begin(), gt_poses.end(), [](const TimedPose& a, const TimedPose& b) {
    return a.t < b.t;
  });
  std::sort(scans.begin(), scans.end(), [](const auto& a, const auto& b) {
    return a.first < b.first;
  });

  std::vector<RawScan> synced;
  for (size_t i = 0; i < scans.size(); ++i) {
    if (static_cast<int>(i) % scan_stride != 0) {
      continue;
    }
    hbot_mrf::Pose2D pose;
    if (!interpolatePose(gt_poses, scans[i].first, pose)) {
      continue;
    }
    auto base_pts = hbot_mrf::laserScanToBasePoints(
      scans[i].second.ranges,
      scans[i].second.angle_min,
      scans[i].second.angle_increment,
      scans[i].second.range_min,
      scans[i].second.range_max,
      laser_x, laser_y, laser_yaw);
    if (base_pts.size() < 20) {
      continue;
    }
    synced.push_back({static_cast<int>(i), scans[i].first, pose, std::move(scans[i].second), std::move(base_pts)});
  }
  return synced;
}

double computeTrueUnknownFrac(
  const std::vector<hbot_mrf::Point2D>& base_pts,
  const hbot_mrf::Pose2D& gt_pose,
  const hbot_mrf::DistanceField& df,
  double unknown_dist_thresh = 0.12) {
  if (base_pts.empty()) {
    return 0.0;
  }
  const auto map_pts = hbot_mrf::transformPoints(base_pts, gt_pose);
  int unk = 0;
  for (const auto& p : map_pts) {
    if (df.query(p.x, p.y, 1.0) > unknown_dist_thresh) {
      ++unk;
    }
  }
  return static_cast<double>(unk) / static_cast<double>(map_pts.size());
}

std::vector<hbot_mrf::Point2D> injectAngularOcclusion(
  const sensor_msgs::msg::LaserScan& scan,
  double start_angle_rad,
  double occ_frac,
  double occ_range_m,
  double laser_x,
  double laser_y,
  double laser_yaw,
  std::mt19937& rng) {
  const size_t n = scan.ranges.size();
  std::vector<float> ranges = scan.ranges;
  const size_t n_block = static_cast<size_t>(std::round(std::clamp(occ_frac, 0.0, 1.0) * n));

  if (n_block > 0 && n > 0) {
    double rel = wrapAngle(start_angle_rad - scan.angle_min);
    if (rel < 0.0) {
      rel += 2.0 * kPi;
    }
    const size_t start_idx =
      static_cast<size_t>(std::floor(rel / scan.angle_increment)) % n;
    std::normal_distribution<double> noise(0.0, 0.01);
    for (size_t k = 0; k < n_block; ++k) {
      const size_t idx = (start_idx + k) % n;
      double r = occ_range_m + noise(rng);
      r = std::clamp(r, static_cast<double>(scan.range_min) + 0.02,
                     static_cast<double>(scan.range_max) - 0.02);
      ranges[idx] = static_cast<float>(r);
    }
  }

  return hbot_mrf::laserScanToBasePoints(
    ranges, scan.angle_min, scan.angle_increment,
    scan.range_min, scan.range_max, laser_x, laser_y, laser_yaw);
}

hbot_mrf::MRFParams makeBaseParams() {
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
  // Explicitly preserve original als_ros row 3 for baseline comparison configs
  p.transition_prob_mat = {
    0.8, 0.0, 0.2,
    0.0, 0.8, 0.2,
    1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0
  };
  return p;
}

}  // namespace

int main(int argc, char** argv) {
  std::string static_bag;
  std::string moderate_bag;
  std::string heavy_bag;
  std::string map_yaml;
  std::string out_dir = "eval/mrf_fclv_phase2";
  double laser_x = 0.0425;
  double laser_y = 0.0;
  double laser_yaw = 0.0;
  int scan_stride = 3;
  uint32_t seed = 20261222;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto next_val = [&](const std::string& name) -> std::string {
      if (i + 1 >= argc) {
        std::cerr << "Missing value for " << name << std::endl;
        std::exit(2);
      }
      return argv[++i];
    };
    if (arg == "--static-bag") static_bag = next_val(arg);
    else if (arg == "--moderate-bag") moderate_bag = next_val(arg);
    else if (arg == "--heavy-bag") heavy_bag = next_val(arg);
    else if (arg == "--map") map_yaml = next_val(arg);
    else if (arg == "--out") out_dir = next_val(arg);
    else if (arg == "--laser-x") laser_x = std::stod(next_val(arg));
    else if (arg == "--laser-y") laser_y = std::stod(next_val(arg));
    else if (arg == "--laser-yaw") laser_yaw = std::stod(next_val(arg));
    else if (arg == "--scan-stride") scan_stride = std::max(1, std::stoi(next_val(arg)));
    else if (arg == "--seed") seed = static_cast<uint32_t>(std::stoul(next_val(arg)));
    else {
      std::cerr << "Unknown arg: " << arg << std::endl;
      return 2;
    }
  }

  if (static_bag.empty() || moderate_bag.empty() || heavy_bag.empty() || map_yaml.empty()) {
    std::cerr << "Required: --static-bag --moderate-bag --heavy-bag --map" << std::endl;
    return 2;
  }

  std::filesystem::create_directories(out_dir);

  hbot_mrf::DistanceField df;
  if (!df.loadFromYaml(map_yaml)) {
    return 1;
  }

  std::vector<DetectorConfig> configs;
  {
    DetectorConfig c{"mrf_paper2019_als", 0.10, makeBaseParams()};
    c.params.unknown_ratio_threshold = 0.70;
    configs.push_back(c);
  }
  {
    DetectorConfig c{"mrf_paper2019_mis_only", 0.10, makeBaseParams()};
    c.params.unknown_ratio_threshold = 1.01;
    configs.push_back(c);
  }
  {
    DetectorConfig c{"mrf_tuned_safe", 0.10, makeBaseParams()};
    c.params.nd_var = 0.060 * 0.060;
    c.params.ed_lambda = 7.5;
    c.params.max_residual_error = 0.60;
    c.params.unknown_ratio_threshold = 0.70;
    // Balanced neutral-unknown transition matrix (matches default MRFParams)
    c.params.transition_prob_mat = {
      0.8, 0.0, 0.2,
      0.0, 0.8, 0.2,
      0.2, 0.2, 0.2
    };
    configs.push_back(c);
  }
  {
    DetectorConfig c{"ablation_sigma_005", 0.10, makeBaseParams()};
    c.params.nd_var = 0.050 * 0.050;
    c.params.unknown_ratio_threshold = 0.70;
    configs.push_back(c);
  }
  {
    DetectorConfig c{"mrf_als_default", 0.10, makeBaseParams()};
    c.params.nd_var = 0.200 * 0.200;
    c.params.ed_lambda = 4.0;
    c.params.max_residual_error = 1.00;
    c.params.unknown_ratio_threshold = 0.70;
    configs.push_back(c);
  }

  // Load strided bags for Exp 2A/2B
  struct WorldBag {
    std::string name;
    std::vector<RawScan> scans;
    std::vector<double> true_unk;
  };

  std::vector<WorldBag> worlds = {
    {"static", loadSyncedBag(static_bag, laser_x, laser_y, laser_yaw, scan_stride), {}},
    {"clutter_moderate", loadSyncedBag(moderate_bag, laser_x, laser_y, laser_yaw, scan_stride), {}},
    {"clutter_heavy", loadSyncedBag(heavy_bag, laser_x, laser_y, laser_yaw, scan_stride), {}},
  };

  for (auto& w : worlds) {
    w.true_unk.reserve(w.scans.size());
    for (const auto& sc : w.scans) {
      w.true_unk.push_back(computeTrueUnknownFrac(sc.base_pts, sc.gt_pose, df, 0.12));
    }
    const double avg_unk =
      std::accumulate(w.true_unk.begin(), w.true_unk.end(), 0.0) /
      std::max<size_t>(1, w.true_unk.size());
    std::cout << std::fixed << std::setprecision(2)
              << "World [" << w.name << "]: " << w.scans.size()
              << " scans, avg true_unknown_frac=" << (avg_unk * 100.0) << "%" << std::endl;
  }

  // === Exp 2A & 2B: Clutter FPR & TPR ===
  struct Pert {
    std::string group;
    std::string label;
    int gt_label;
    double dx;
    double dy;
    double dyaw_rad;
  };

  const std::vector<double> trans_levels = {0.15, 0.20, 0.30, 0.50, 1.00, 2.00};
  const std::vector<double> rot_levels = {5.0, 10.0, 15.0, 30.0};
  const std::vector<double> par_levels = {0.20, 0.30};

  std::ofstream csv2ab(out_dir + "/exp2ab_clutter_results.csv");
  csv2ab << "world,config,scan_idx,true_unknown_frac,scenario_group,perturbation_label,"
         << "gt_label,failure_prob,is_failed,expected_mis_ratio,expected_unk_ratio,"
         << "mean_residual,num_points,compute_time_ms\n";
  csv2ab << std::fixed << std::setprecision(6);

  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> ang_dist(-kPi, kPi);
  std::uniform_real_distribution<double> jr_dist(0.01, 0.04);
  std::uniform_real_distribution<double> jy_dist(-2.0, 2.0);

  for (const auto& w : worlds) {
    std::vector<std::vector<Pert>> perts(w.scans.size());
    for (size_t si = 0; si < w.scans.size(); ++si) {
      auto& pv = perts[si];
      pv.push_back({"aligned_zero", "zero", 0, 0.0, 0.0, 0.0});
      for (int j = 0; j < 2; ++j) {
        const double r = jr_dist(rng);
        const double th = ang_dist(rng);
        pv.push_back({"aligned_jitter", "jitter_" + std::to_string(j + 1), 0,
                      r * std::cos(th), r * std::sin(th), deg2rad(jy_dist(rng))});
      }
      const double dir = ang_dist(rng);
      for (double d : trans_levels) {
        std::ostringstream lbl;
        lbl << std::fixed << std::setprecision(2) << "t_" << d << "m";
        pv.push_back({"trans_sweep", lbl.str(), 1, d * std::cos(dir), d * std::sin(dir), 0.0});
      }
      const double sign = (si % 2 == 0) ? 1.0 : -1.0;
      for (double deg : rot_levels) {
        std::ostringstream lbl;
        lbl << std::fixed << std::setprecision(0) << "r_" << deg << "deg";
        pv.push_back({"rot_sweep", lbl.str(), 1, 0.0, 0.0, sign * deg2rad(deg)});
      }
      const double hyaw = w.scans[si].gt_pose.yaw;
      for (double d : par_levels) {
        std::ostringstream lbl;
        lbl << std::fixed << std::setprecision(2) << "par_" << d << "m";
        pv.push_back({"partial_overlap", lbl.str(), 1,
                      sign * d * std::cos(hyaw), sign * d * std::sin(hyaw), 0.0});
      }
    }

    for (const auto& cfg : configs) {
      hbot_mrf::MRFFailureDetector det_alg(cfg.params);
      int zero_fp = 0, zero_n = 0;
      for (size_t si = 0; si < w.scans.size(); ++si) {
        const auto& sc = w.scans[si];
        for (const auto& pt : perts[si]) {
          const hbot_mrf::Pose2D ep{
            sc.gt_pose.x + pt.dx, sc.gt_pose.y + pt.dy, wrapAngle(sc.gt_pose.yaw + pt.dyaw_rad)};
          const auto mp_raw = hbot_mrf::transformPoints(sc.base_pts, ep);
          const auto mp = hbot_mrf::voxelGridDownsample(mp_raw, cfg.voxel_size);
          const auto res_vec = hbot_mrf::computeResiduals(mp, df, cfg.params.max_residual_error);
          const auto det = det_alg.detect(res_vec);
          if (!det.valid) continue;

          csv2ab << w.name << "," << cfg.name << "," << sc.scan_idx << ","
                 << w.true_unk[si] << "," << pt.group << "," << pt.label << ","
                 << pt.gt_label << "," << det.failure_probability << ","
                 << (det.is_failed ? 1 : 0) << "," << det.expected_mis_ratio << ","
                 << det.expected_unk_ratio << "," << det.mean_residual << ","
                 << det.num_used_points << "," << det.compute_time_ms << "\n";
          if (pt.group == "aligned_zero") {
            ++zero_n;
            if (det.is_failed) ++zero_fp;
          }
        }
      }
      std::cout << std::fixed << std::setprecision(2)
                << "  [Exp2AB] " << w.name << " | " << cfg.name
                << " | aligned_zero_FPR=" << (100.0 * zero_fp / std::max(1, zero_n)) << "%"
                << std::endl;
    }
  }
  csv2ab.close();

  // === Exp 2C: Angular Occlusion Cliff (0% -> 90% on static scans) ===
  std::ofstream csv2c(out_dir + "/exp2c_occlusion_cliff.csv");
  csv2c << "config,scan_idx,occ_pct,failure_prob,is_failed,expected_mis_ratio,"
        << "expected_unk_ratio,mean_residual,num_points\n";
  csv2c << std::fixed << std::setprecision(6);

  const std::vector<int> occ_levels = {0, 10, 20, 30, 40, 50, 60, 70, 80, 90};
  const auto& static_scans = worlds[0].scans;
  std::vector<size_t> occ_idxs;
  for (size_t i = 0; i < static_scans.size(); i += 2) {
    occ_idxs.push_back(i);
  }
  std::cout << "[Exp2C] Evaluating occlusion cliff on " << occ_idxs.size() << " static scans..."
            << std::endl;

  for (const auto& cfg : configs) {
    hbot_mrf::MRFFailureDetector det_alg(cfg.params);
    std::mt19937 occ_rng(seed + 77);
    std::uniform_real_distribution<double> az_dist(-kPi, kPi);
    for (size_t si : occ_idxs) {
      const auto& sc = static_scans[si];
      const double start_az = az_dist(occ_rng);
      for (int pct : occ_levels) {
        auto bp = injectAngularOcclusion(
          sc.msg, start_az, pct / 100.0, 0.45, laser_x, laser_y, laser_yaw, occ_rng);
        const auto mp_raw = hbot_mrf::transformPoints(bp, sc.gt_pose);
        const auto mp = hbot_mrf::voxelGridDownsample(mp_raw, cfg.voxel_size);
        const auto res_vec = hbot_mrf::computeResiduals(mp, df, cfg.params.max_residual_error);
        const auto det = det_alg.detect(res_vec);
        if (!det.valid) continue;
        csv2c << cfg.name << "," << sc.scan_idx << "," << pct << ","
              << det.failure_probability << "," << (det.is_failed ? 1 : 0) << ","
              << det.expected_mis_ratio << "," << det.expected_unk_ratio << ","
              << det.mean_residual << "," << det.num_used_points << "\n";
      }
    }
  }
  csv2c.close();

  // === Exp 2D: Continuous 8 Hz Temporal Reliability Sequences (stride=1 on clutter_moderate) ===
  const auto full_mod = loadSyncedBag(moderate_bag, laser_x, laser_y, laser_yaw, 1);
  const double t0 = full_mod.empty() ? 0.0 : full_mod.front().t;
  std::cout << "[Exp2D] Loaded full moderate clutter stream: " << full_mod.size()
            << " frames (~" << (full_mod.back().t - t0) << " s)" << std::endl;

  std::ofstream csv2d(out_dir + "/exp2d_temporal_sequences.csv");
  csv2d << "scenario,config,frame_idx,rel_time_s,gt_failed,injected_err_m,injected_occ_pct,"
        << "single_p_fail,single_is_failed,reliability,temporal_is_failed\n";
  csv2d << std::fixed << std::setprecision(6);

  struct FrameObs {
    int frame_idx;
    double rel_t;
    int gt_failed;
    double err_m;
    int occ_pct;
    double delta_dist;
    double delta_yaw;
    double single_p_fail;
    int single_is_failed;
  };

  auto run_stream = [&](const std::string& scenario, const std::string& cfg_name,
                        const hbot_mrf::MRFParams& mp_params) -> std::vector<FrameObs> {
    hbot_mrf::MRFFailureDetector det_alg(mp_params);
    std::mt19937 srng(seed + 1001);
    std::vector<FrameObs> obs;
    obs.reserve(full_mod.size());

    hbot_mrf::Pose2D prev_pose{};
    bool has_prev = false;

    for (size_t i = 0; i < full_mod.size(); ++i) {
      const auto& sc = full_mod[i];
      const double rt = sc.t - t0;
      double err_m = 0.0;
      int occ_pct = 0;
      int gt_failed = 0;

      auto bp = sc.base_pts;
      hbot_mrf::Pose2D ep = sc.gt_pose;

      if (scenario == "S1_transient_occlusions") {
        // Bursts of 1, 2, 3, 5 consecutive frames of 85% occlusion
        const std::vector<std::pair<double, int>> bursts = {
          {25.0, 1}, {60.0, 2}, {100.0, 3}, {140.0, 5}
        };
        for (const auto& [bt, blen] : bursts) {
          const double dt = rt - bt;
          if (dt >= 0.0 && dt < blen * 0.125) {
            occ_pct = 85;
            bp = injectAngularOcclusion(
              sc.msg, sc.gt_pose.yaw - 1.2, 0.85, 0.45, laser_x, laser_y, laser_yaw, srng);
            break;
          }
        }
      } else if (scenario == "S2_kidnapped_relocalize") {
        if (rt >= 35.0 && rt < 55.0) {
          err_m = 0.30;
          gt_failed = 1;
          ep.x += 0.30 * std::cos(0.4);
          ep.y += 0.30 * std::sin(0.4);
        } else if (rt >= 90.0 && rt < 110.0) {
          err_m = 1.00;
          gt_failed = 1;
          ep.x += 1.00 * std::cos(-2.1);
          ep.y += 1.00 * std::sin(-2.1);
        }
      } else if (scenario == "S3_gradual_drift") {
        if (rt >= 30.0 && rt < 65.0) {
          err_m = 0.02 * (rt - 30.0);  // linear up to 0.70 m
          gt_failed = (err_m >= 0.20) ? 1 : 0;
          ep.x += err_m * std::cos(sc.gt_pose.yaw);
          ep.y += err_m * std::sin(sc.gt_pose.yaw);
        }
      }

      double d_dist = 0.0, d_yaw = 0.0;
      if (has_prev) {
        d_dist = std::hypot(ep.x - prev_pose.x, ep.y - prev_pose.y);
        d_yaw = wrapAngle(ep.yaw - prev_pose.yaw);
      }
      prev_pose = ep;
      has_prev = true;

      const auto mp_raw = hbot_mrf::transformPoints(bp, ep);
      const auto mp = hbot_mrf::voxelGridDownsample(mp_raw, 0.10);
      const auto rv = hbot_mrf::computeResiduals(mp, df, mp_params.max_residual_error);
      const auto det = det_alg.detect(rv);
      if (!det.valid) continue;

      obs.push_back({static_cast<int>(i), rt, gt_failed, err_m, occ_pct,
                     d_dist, d_yaw, det.failure_probability, det.is_failed ? 1 : 0});
    }

    hbot_mrf::TemporalReliabilityFilter tf;
    for (const auto& o : obs) {
      const auto st = tf.update(o.single_p_fail, o.delta_dist, o.delta_yaw);
      csv2d << scenario << "," << cfg_name << "," << o.frame_idx << "," << o.rel_t << ","
            << o.gt_failed << "," << o.err_m << "," << o.occ_pct << ","
            << o.single_p_fail << "," << o.single_is_failed << ","
            << st.reliability << "," << (st.is_failed ? 1 : 0) << "\n";
    }
    return obs;
  };

  auto obs_s1_paper = run_stream("S1_transient_occlusions", "mrf_paper2019_als", configs[0].params);
  auto obs_s2_paper = run_stream("S2_kidnapped_relocalize", "mrf_paper2019_als", configs[0].params);
  run_stream("S3_gradual_drift", "mrf_paper2019_als", configs[0].params);
  run_stream("S1_transient_occlusions", "mrf_tuned_safe", configs[2].params);
  run_stream("S2_kidnapped_relocalize", "mrf_tuned_safe", configs[2].params);
  run_stream("S3_gradual_drift", "mrf_tuned_safe", configs[2].params);
  csv2d.close();

  // === S4: Temporal Filter Parameter Sweep (Pareto trade-off) ===
  std::ofstream csv2a(out_dir + "/exp2d_temporal_ablation.csv");
  csv2a << "sensor_fpr,fail_threshold,s1_false_alarm_frames,s1_absorbed_max_burst,"
        << "s2_det_lat_jump1_frames,s2_rec_lat_jump1_frames,"
        << "s2_det_lat_jump2_frames,s2_rec_lat_jump2_frames\n";

  const std::vector<double> fprs = {0.05, 0.10, 0.15, 0.20, 0.25};
  const std::vector<double> fths = {0.20, 0.30, 0.50};

  for (double sfpr : fprs) {
    for (double fth : fths) {
      hbot_mrf::TemporalFilterParams tp;
      tp.sensor_fpr = sfpr;
      tp.sensor_tpr = 0.85;
      tp.fail_threshold = fth;
      tp.recover_threshold = 0.70;

      // S1 evaluation
      hbot_mrf::TemporalReliabilityFilter tf1(tp);
      int s1_fp = 0;
      std::vector<std::pair<double, int>> bursts = {{25.0, 1}, {60.0, 2}, {100.0, 3}, {140.0, 5}};
      std::vector<bool> burst_triggered(bursts.size(), false);
      for (const auto& o : obs_s1_paper) {
        const auto st = tf1.update(o.single_p_fail, o.delta_dist, o.delta_yaw);
        if (st.is_failed) ++s1_fp;
        for (size_t b = 0; b < bursts.size(); ++b) {
          if (o.rel_t >= bursts[b].first - 0.05 && o.rel_t <= bursts[b].first + bursts[b].second * 0.125 + 1.0) {
            if (st.is_failed) burst_triggered[b] = true;
          }
        }
      }
      int max_absorbed = 0;
      for (size_t b = 0; b < bursts.size(); ++b) {
        if (!burst_triggered[b]) max_absorbed = bursts[b].second;
      }

      // S2 latency evaluation
      hbot_mrf::TemporalReliabilityFilter tf2(tp);
      int d1 = -1, r1 = -1, d2 = -1, r2 = -1;
      for (const auto& o : obs_s2_paper) {
        const auto st = tf2.update(o.single_p_fail, o.delta_dist, o.delta_yaw);
        if (o.rel_t >= 35.0 && o.rel_t < 55.0 && d1 < 0 && st.is_failed) {
          d1 = static_cast<int>(std::round((o.rel_t - 35.0) * 8.0)) + 1;
        }
        if (o.rel_t >= 55.0 && o.rel_t < 90.0 && r1 < 0 && !st.is_failed) {
          r1 = static_cast<int>(std::round((o.rel_t - 55.0) * 8.0)) + 1;
        }
        if (o.rel_t >= 90.0 && o.rel_t < 110.0 && d2 < 0 && st.is_failed) {
          d2 = static_cast<int>(std::round((o.rel_t - 90.0) * 8.0)) + 1;
        }
        if (o.rel_t >= 110.0 && o.rel_t < 145.0 && r2 < 0 && !st.is_failed) {
          r2 = static_cast<int>(std::round((o.rel_t - 110.0) * 8.0)) + 1;
        }
      }

      csv2a << sfpr << "," << fth << "," << s1_fp << "," << max_absorbed << ","
            << d1 << "," << r1 << "," << d2 << "," << r2 << "\n";
    }
  }
  csv2a.close();

  std::cout << "Phase 2 evaluation complete! Outputs saved in " << out_dir << std::endl;
  return 0;
}
