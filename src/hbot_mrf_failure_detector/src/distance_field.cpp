#include "hbot_mrf_failure_detector/distance_field.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>

namespace hbot_mrf {

bool DistanceField::loadFromYaml(const std::string& yaml_path) {
  YAML::Node config;
  try {
    config = YAML::LoadFile(yaml_path);
  } catch (const std::exception& e) {
    std::cerr << "[DistanceField] Failed to load YAML '" << yaml_path << "': " << e.what()
              << std::endl;
    return false;
  }

  if (!config["image"] || !config["resolution"] || !config["origin"]) {
    std::cerr << "[DistanceField] Missing required keys (image, resolution, origin) in "
              << yaml_path << std::endl;
    return false;
  }

  std::filesystem::path image_path = config["image"].as<std::string>();
  if (image_path.is_relative()) {
    image_path = std::filesystem::path(yaml_path).parent_path() / image_path;
  }

  const double resolution = config["resolution"].as<double>();
  const auto origin = config["origin"];
  if (!origin.IsSequence() || origin.size() < 2 || resolution <= 0.0) {
    std::cerr << "[DistanceField] Invalid resolution or origin in " << yaml_path << std::endl;
    return false;
  }
  const double origin_x = origin[0].as<double>();
  const double origin_y = origin[1].as<double>();
  const int negate = config["negate"] ? config["negate"].as<int>() : 0;
  const double occupied_thresh =
    config["occupied_thresh"] ? config["occupied_thresh"].as<double>() : 0.65;

  cv::Mat img = cv::imread(image_path.string(), cv::IMREAD_GRAYSCALE);
  if (img.empty()) {
    std::cerr << "[DistanceField] Failed to read map image '" << image_path.string() << "'"
              << std::endl;
    return false;
  }

  // Flip vertically so row gy=0 corresponds to origin_y (bottom of map), matching OccupancyGrid.
  cv::Mat flipped;
  cv::flip(img, flipped, 0);

  cv::Mat occupied_mask(flipped.rows, flipped.cols, CV_8UC1, cv::Scalar(0));
  for (int gy = 0; gy < flipped.rows; ++gy) {
    const uint8_t* src_row = flipped.ptr<uint8_t>(gy);
    uint8_t* occ_row = occupied_mask.ptr<uint8_t>(gy);
    for (int gx = 0; gx < flipped.cols; ++gx) {
      const double pixel = static_cast<double>(src_row[gx]);
      const double occ_prob = (negate == 0) ? ((255.0 - pixel) / 255.0) : (pixel / 255.0);
      if (occ_prob >= occupied_thresh) {
        occ_row[gx] = 1;
      }
    }
  }

  meta_.resolution = resolution;
  meta_.origin_x = origin_x;
  meta_.origin_y = origin_y;
  meta_.width = flipped.cols;
  meta_.height = flipped.rows;

  computeFromOccupancyMask(occupied_mask);
  return true;
}

void DistanceField::loadFromGrid(
  int width,
  int height,
  double resolution,
  double origin_x,
  double origin_y,
  const std::vector<int8_t>& data,
  int8_t occ_thresh) {
  if (width <= 0 || height <= 0 || resolution <= 0.0 ||
      static_cast<int>(data.size()) < width * height) {
    dist_field_.release();
    return;
  }

  cv::Mat occupied_mask(height, width, CV_8UC1, cv::Scalar(0));
  for (int gy = 0; gy < height; ++gy) {
    uint8_t* occ_row = occupied_mask.ptr<uint8_t>(gy);
    const int base = gy * width;
    for (int gx = 0; gx < width; ++gx) {
      if (data[base + gx] >= occ_thresh) {
        occ_row[gx] = 1;
      }
    }
  }

  meta_.resolution = resolution;
  meta_.origin_x = origin_x;
  meta_.origin_y = origin_y;
  meta_.width = width;
  meta_.height = height;

  computeFromOccupancyMask(occupied_mask);
}

void DistanceField::computeFromOccupancyMask(const cv::Mat& occupied_mask) {
  // cv::distanceTransform computes distance to the nearest zero pixel.
  cv::Mat free_mask(occupied_mask.rows, occupied_mask.cols, CV_8UC1, cv::Scalar(255));
  int occ_count = 0;
  for (int gy = 0; gy < occupied_mask.rows; ++gy) {
    const uint8_t* occ_row = occupied_mask.ptr<uint8_t>(gy);
    uint8_t* free_row = free_mask.ptr<uint8_t>(gy);
    for (int gx = 0; gx < occupied_mask.cols; ++gx) {
      if (occ_row[gx] != 0) {
        free_row[gx] = 0;
        ++occ_count;
      }
    }
  }

  if (occ_count == 0) {
    dist_field_ = cv::Mat(occupied_mask.rows, occupied_mask.cols, CV_32FC1, cv::Scalar(1e6f));
    return;
  }

  cv::Mat dist_px;
  cv::distanceTransform(free_mask, dist_px, cv::DIST_L2, cv::DIST_MASK_PRECISE);
  dist_px.convertTo(dist_field_, CV_32FC1, meta_.resolution);
}

double DistanceField::query(double x, double y, double max_dist) const {
  if (dist_field_.empty()) {
    return max_dist;
  }
  const int gx = static_cast<int>(std::floor((x - meta_.origin_x) / meta_.resolution));
  const int gy = static_cast<int>(std::floor((y - meta_.origin_y) / meta_.resolution));
  if (gx < 0 || gx >= meta_.width || gy < 0 || gy >= meta_.height) {
    return max_dist;
  }
  const double d = static_cast<double>(dist_field_.at<float>(gy, gx));
  return std::clamp(d, 0.0, max_dist);
}

}  // namespace hbot_mrf
