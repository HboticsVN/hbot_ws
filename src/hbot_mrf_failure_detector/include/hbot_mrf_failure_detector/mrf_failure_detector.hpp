#ifndef HBOT_MRF_FAILURE_DETECTOR_MRF_FAILURE_DETECTOR_HPP_
#define HBOT_MRF_FAILURE_DETECTOR_MRF_FAILURE_DETECTOR_HPP_

#include <array>
#include <cstdint>
#include <vector>

namespace hbot_mrf {

enum MeasurementClass : int {
  ALIGNED = 0,
  MISALIGNED = 1,
  UNKNOWN = 2
};

struct MRFParams {
  double nd_mean = 0.0;
  double nd_var = 0.075 * 0.075;       // Akai RA-L 2019: sigma = 0.075 m
  double ed_lambda = 10.1;             // Akai RA-L 2019: lambda = 10.1
  double max_residual_error = 0.6;     // Akai RA-L 2019: e_max = 0.6 m
  double residual_error_reso = 0.05;
  int min_valid_residual_errors = 10;
  int max_residual_errors = 200;
  int max_lbp_iterations = 1000;
  int sampling_num = 1000;
  double misalignment_ratio_threshold = 0.1;
  double unknown_ratio_threshold = 0.7;  // Set > 1.0 (e.g. 1.01) for pure RA-L 2019 MIS-only rule
  double failure_prob_threshold = 0.5;
  // Balanced transition matrix: row 3 = 0.2 makes column 3 (unknown) neutral so
  // unmapped clutter does not propagate yellow 'unknown' labels onto true map walls.
  // (Original als_ros row 3 was {1/3, 1/3, 1/3}.)
  std::array<double, 9> transition_prob_mat = {
    0.8, 0.0, 0.2,
    0.0, 0.8, 0.2,
    0.2, 0.2, 0.2
  };
  bool use_fclv = true;                // Set false for independent-ray baseline
  uint32_t rng_seed = 42;
};

struct DetectionResult {
  bool valid = false;
  double failure_probability = -1.0;
  bool is_failed = false;
  double expected_mis_ratio = 0.0;
  double expected_unk_ratio = 0.0;
  double mean_residual = 0.0;
  double median_residual = 0.0;
  int num_used_points = 0;
  int lbp_iterations_run = 0;
  double compute_time_ms = 0.0;
  std::vector<int> used_indices;
  std::vector<std::array<double, 3>> posteriors;
  std::vector<int> classes;
};

class MRFFailureDetector {
public:
  explicit MRFFailureDetector(const MRFParams& params = MRFParams());

  void setParams(const MRFParams& params);
  const MRFParams& params() const { return params_; }

  DetectionResult detect(const std::vector<double>& residuals) const;

private:
  double calcNormal(double e) const;
  double calcExponential(double e) const;
  double calcUniform() const;
  std::array<double, 3> transitionMessage(const std::array<double, 3>& probs) const;

  MRFParams params_;
  double nd_norm_const_ = 0.0;
  double ed_norm_const_ = 0.0;
};

}  // namespace hbot_mrf

#endif  // HBOT_MRF_FAILURE_DETECTOR_MRF_FAILURE_DETECTOR_HPP_
