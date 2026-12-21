#ifndef HBOT_MRF_FAILURE_DETECTOR_TEMPORAL_RELIABILITY_FILTER_HPP_
#define HBOT_MRF_FAILURE_DETECTOR_TEMPORAL_RELIABILITY_FILTER_HPP_

namespace hbot_mrf {

struct TemporalFilterParams {
  double initial_reliability = 0.95;
  double base_decay = 0.01;          // c0 per scan step
  double dist_decay_rate = 0.05;     // cd per meter moved
  double yaw_decay_rate = 0.05;      // c_theta per rad rotated
  double min_stay_prob = 0.50;
  double max_stay_prob = 0.999;
  double recovery_prob = 0.02;       // beta_rec: P(L_t = 1 | L_{t-1} = 0)
  double sensor_tpr = 0.85;          // P(obs_fail | L_t = 0)
  double sensor_fpr = 0.15;          // P(obs_fail | L_t = 1)
  double fail_threshold = 0.30;      // hysteresis enter-failure threshold
  double recover_threshold = 0.70;   // hysteresis exit-failure threshold
};

struct TemporalFilterState {
  double reliability = 0.95;
  double predicted_reliability = 0.95;
  bool is_failed = false;
  int consecutive_fail_obs = 0;
};

// Binary-state Bayes filter maintaining localization reliability r_t = P(localized_t | z_{1:t}, u_{1:t}).
// Fuses single-frame MRF-FCLV failure_probability with motion-dependent uncertainty decay and hysteresis.
class TemporalReliabilityFilter {
public:
  explicit TemporalReliabilityFilter(const TemporalFilterParams& params = TemporalFilterParams());

  void setParams(const TemporalFilterParams& params);
  const TemporalFilterParams& params() const { return params_; }
  const TemporalFilterState& state() const { return state_; }

  void reset();
  TemporalFilterState update(double p_failure, double delta_dist = 0.0, double delta_yaw = 0.0);

private:
  TemporalFilterParams params_;
  TemporalFilterState state_;
};

}  // namespace hbot_mrf

#endif  // HBOT_MRF_FAILURE_DETECTOR_TEMPORAL_RELIABILITY_FILTER_HPP_
