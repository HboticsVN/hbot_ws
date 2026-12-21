#include "hbot_mrf_failure_detector/scan_utils.hpp"

#include <cmath>
#include <map>
#include <utility>

namespace hbot_mrf {

std::vector<Point2D> laserScanToBasePoints(
  const std::vector<float>& ranges,
  double angle_min,
  double angle_increment,
  double range_min,
  double range_max,
  double laser_x,
  double laser_y,
  double laser_yaw) {
  std::vector<Point2D> pts;
  pts.reserve(ranges.size());

  const double cy = std::cos(laser_yaw);
  const double sy = std::sin(laser_yaw);

  for (size_t i = 0; i < ranges.size(); ++i) {
    const double r = static_cast<double>(ranges[i]);
    if (!std::isfinite(r) || r <= range_min || r >= range_max) {
      continue;
    }
    const double angle = angle_min + static_cast<double>(i) * angle_increment;
    const double lx = r * std::cos(angle);
    const double ly = r * std::sin(angle);

    Point2D p;
    p.x = laser_x + cy * lx - sy * ly;
    p.y = laser_y + sy * lx + cy * ly;
    pts.push_back(p);
  }
  return pts;
}

std::vector<Point2D> transformPoints(
  const std::vector<Point2D>& pts,
  const Pose2D& pose) {
  std::vector<Point2D> out;
  out.reserve(pts.size());
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  for (const auto& p : pts) {
    Point2D q;
    q.x = pose.x + c * p.x - s * p.y;
    q.y = pose.y + s * p.x + c * p.y;
    out.push_back(q);
  }
  return out;
}

std::vector<Point2D> voxelGridDownsample(
  const std::vector<Point2D>& pts,
  double voxel_size) {
  if (voxel_size <= 0.0 || pts.empty()) {
    return pts;
  }

  struct Accum {
    double sum_x = 0.0;
    double sum_y = 0.0;
    int count = 0;
  };

  std::map<std::pair<int, int>, Accum> grid;
  for (const auto& p : pts) {
    const int ix = static_cast<int>(std::floor(p.x / voxel_size));
    const int iy = static_cast<int>(std::floor(p.y / voxel_size));
    auto& acc = grid[{ix, iy}];
    acc.sum_x += p.x;
    acc.sum_y += p.y;
    acc.count += 1;
  }

  std::vector<Point2D> out;
  out.reserve(grid.size());
  for (const auto& kv : grid) {
    const auto& acc = kv.second;
    out.push_back({acc.sum_x / acc.count, acc.sum_y / acc.count});
  }
  return out;
}

std::vector<double> computeResiduals(
  const std::vector<Point2D>& map_pts,
  const DistanceField& df,
  double max_residual_error) {
  std::vector<double> residuals;
  residuals.reserve(map_pts.size());
  for (const auto& p : map_pts) {
    residuals.push_back(df.query(p.x, p.y, max_residual_error));
  }
  return residuals;
}

}  // namespace hbot_mrf
