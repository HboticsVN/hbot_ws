#ifndef HBOT_MRF_FAILURE_DETECTOR_DISTANCE_FIELD_HPP_
#define HBOT_MRF_FAILURE_DETECTOR_DISTANCE_FIELD_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace hbot_mrf {

struct MapMetadata {
  double resolution = 0.05;
  double origin_x = 0.0;
  double origin_y = 0.0;
  int width = 0;
  int height = 0;
};

class DistanceField {
public:
  DistanceField() = default;

  bool loadFromYaml(const std::string& yaml_path);

  void loadFromGrid(
    int width,
    int height,
    double resolution,
    double origin_x,
    double origin_y,
    const std::vector<int8_t>& data,
    int8_t occ_thresh = 65);

  bool isReady() const { return !dist_field_.empty(); }
  const MapMetadata& metadata() const { return meta_; }

  // Returns Euclidean distance (meters) to nearest occupied cell, clamped to max_dist.
  // Out-of-bounds queries return max_dist.
  double query(double x, double y, double max_dist) const;

private:
  void computeFromOccupancyMask(const cv::Mat& occupied_mask);

  MapMetadata meta_;
  // CV_32FC1, indexed (gy, gx) where gy=0 corresponds to origin_y (bottom of map).
  cv::Mat dist_field_;
};

}  // namespace hbot_mrf

#endif  // HBOT_MRF_FAILURE_DETECTOR_DISTANCE_FIELD_HPP_
