#ifndef HBOT_MRF_FAILURE_DETECTOR_SCAN_UTILS_HPP_
#define HBOT_MRF_FAILURE_DETECTOR_SCAN_UTILS_HPP_

#include <vector>

#include "hbot_mrf_failure_detector/distance_field.hpp"

namespace hbot_mrf {

struct Point2D {
  double x = 0.0;
  double y = 0.0;
};

struct Pose2D {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

// Converts LaserScan ranges into 2D points expressed in base_footprint frame.
std::vector<Point2D> laserScanToBasePoints(
  const std::vector<float>& ranges,
  double angle_min,
  double angle_increment,
  double range_min,
  double range_max,
  double laser_x = 0.0425,
  double laser_y = 0.0,
  double laser_yaw = 0.0);

// Transforms points from base_footprint frame into map/world frame using 2D pose.
std::vector<Point2D> transformPoints(
  const std::vector<Point2D>& pts,
  const Pose2D& pose);

// Deterministic 2D voxel-grid centroid downsampling (sorted voxel key order).
std::vector<Point2D> voxelGridDownsample(
  const std::vector<Point2D>& pts,
  double voxel_size);

// Queries DistanceField for each point, clamping each residual to [0, max_residual_error].
std::vector<double> computeResiduals(
  const std::vector<Point2D>& map_pts,
  const DistanceField& df,
  double max_residual_error);

}  // namespace hbot_mrf

#endif  // HBOT_MRF_FAILURE_DETECTOR_SCAN_UTILS_HPP_
