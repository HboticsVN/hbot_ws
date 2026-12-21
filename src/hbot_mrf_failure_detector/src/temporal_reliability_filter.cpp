#include "hbot_mrf_failure_detector/temporal_reliability_filter.hpp"

#include <algorithm>
#include <cmath>

namespace hbot_mrf {

TemporalReliabilityFilter::TemporalReliabilityFilter(const TemporalFilterParams& params) {
  setParams(params);
}

void TemporalReliabilityFilter::setParams(const TemporalFilterParams& params) {
  params_ = params;
  reset();
}

void TemporalReliabilityFilter::reset() {
  state_.reliability = std::clamp(params_.initial_reliability, 1e-6, 1.0 - 1e-6);
  state_.predicted_reliability = state_.reliability;
  state_.is_failed = (state_.reliability < params_.fail_threshold);
  state_.consecutive_fail_obs = 0;
}

TemporalFilterState TemporalReliabilityFilter::update(
  double p_failure,
  double delta_dist,
  double delta_yaw) {
  const double p_fail = std::isfinite(p_failure) ? std::clamp(p_failure, 0.0, 1.0) : 0.5;
  const double d_abs = std::isfinite(delta_dist) ? std::abs(delta_dist) : 0.0;
  const double y_abs = std::isfinite(delta_yaw) ? std::abs(delta_yaw) : 0.0;

  // Prediction step (motion-dependent decay + small recovery probability)
  const double alpha_stay = std::clamp(
    1.0 - params_.base_decay - params_.dist_decay_rate * d_abs - params_.yaw_decay_rate * y_abs,
    params_.min_stay_prob,
    params_.max_stay_prob);
  const double r_prev = state_.reliability;
  const double r_pred = std::clamp(
    alpha_stay * r_prev + params_.recovery_prob * (1.0 - r_prev),
    1e-6,
    1.0 - 1e-6);

  // Soft observation likelihoods derived from sensor TPR/FPR model
  const double l1 = (1.0 - p_fail) * (1.0 - params_.sensor_fpr) + p_fail * params_.sensor_fpr;
  const double l0 = p_fail * params_.sensor_tpr + (1.0 - p_fail) * (1.0 - params_.sensor_tpr);

  const double denom = l1 * r_pred + l0 * (1.0 - r_pred);
  const double r_post = (denom > 1e-12)
    ? std::clamp((l1 * r_pred) / denom, 1e-6, 1.0 - 1e-6)
    : r_pred;

  state_.predicted_reliability = r_pred;
  state_.reliability = r_post;

  if (p_fail > 0.5) {
    ++state_.consecutive_fail_obs;
  } else {
    state_.consecutive_fail_obs = 0;
  }

  // Hysteresis alarm latch
  if (!state_.is_failed && r_post < params_.fail_threshold) {
    state_.is_failed = true;
  } else if (state_.is_failed && r_post > params_.recover_threshold) {
    state_.is_failed = false;
  }

  return state_;
}

}  // namespace hbot_mrf
