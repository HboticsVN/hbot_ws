#include "hbot_mrf_failure_detector/mrf_failure_detector.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <random>

namespace hbot_mrf {

namespace {

constexpr double kPi = 3.14159265358979323846;

inline void normalizeVec3(std::array<double, 3>& v) {
  const double sum = v[0] + v[1] + v[2];
  if (sum > 0.0 && std::isfinite(sum)) {
    v[0] /= sum;
    v[1] /= sum;
    v[2] /= sum;
  } else {
    v[0] = 1.0 / 3.0;
    v[1] = 1.0 / 3.0;
    v[2] = 1.0 / 3.0;
  }
}

inline std::array<double, 3> hadamardVec3(
  const std::array<double, 3>& a,
  const std::array<double, 3>& b) {
  return {a[0] * b[0], a[1] * b[1], a[2] * b[2]};
}

inline double l2DiffVec3(
  const std::array<double, 3>& a,
  const std::array<double, 3>& b) {
  const double d0 = a[0] - b[0];
  const double d1 = a[1] - b[1];
  const double d2 = a[2] - b[2];
  return std::sqrt(d0 * d0 + d1 * d1 + d2 * d2);
}

inline int argmaxVec3(const std::array<double, 3>& v) {
  if (v[ALIGNED] > v[MISALIGNED] && v[ALIGNED] > v[UNKNOWN]) {
    return ALIGNED;
  }
  if (v[MISALIGNED] > v[ALIGNED] && v[MISALIGNED] > v[UNKNOWN]) {
    return MISALIGNED;
  }
  return UNKNOWN;
}

}  // namespace

MRFFailureDetector::MRFFailureDetector(const MRFParams& params) {
  setParams(params);
}

void MRFFailureDetector::setParams(const MRFParams& params) {
  params_ = params;
  nd_norm_const_ = 1.0 / std::sqrt(2.0 * kPi * params_.nd_var);
  const double denom = 1.0 - std::exp(-params_.ed_lambda * params_.max_residual_error);
  ed_norm_const_ = (denom > 1e-12) ? (params_.ed_lambda / denom) : params_.ed_lambda;
}

double MRFFailureDetector::calcNormal(double e) const {
  const double diff = e - params_.nd_mean;
  const double pdf = 2.0 * nd_norm_const_ * std::exp(-(diff * diff) / (2.0 * params_.nd_var));
  return (0.95 * pdf + 0.05 / params_.max_residual_error) * params_.residual_error_reso;
}

double MRFFailureDetector::calcExponential(double e) const {
  const double pdf = ed_norm_const_ * std::exp(-params_.ed_lambda * e);
  return (0.95 * pdf + 0.05 / params_.max_residual_error) * params_.residual_error_reso;
}

double MRFFailureDetector::calcUniform() const {
  return (1.0 / params_.max_residual_error) * params_.residual_error_reso;
}

std::array<double, 3> MRFFailureDetector::transitionMessage(
  const std::array<double, 3>& probs) const {
  const auto& tm = params_.transition_prob_mat;
  return {
    tm[0] * probs[ALIGNED] + tm[1] * probs[MISALIGNED] + tm[2] * probs[UNKNOWN],
    tm[3] * probs[ALIGNED] + tm[4] * probs[MISALIGNED] + tm[5] * probs[UNKNOWN],
    tm[6] * probs[ALIGNED] + tm[7] * probs[MISALIGNED] + tm[8] * probs[UNKNOWN]
  };
}

DetectionResult MRFFailureDetector::detect(const std::vector<double>& residuals) const {
  const auto t0 = std::chrono::steady_clock::now();
  DetectionResult result;

  std::vector<double> valid_e;
  std::vector<int> valid_idx;
  valid_e.reserve(residuals.size());
  valid_idx.reserve(residuals.size());

  for (size_t i = 0; i < residuals.size(); ++i) {
    const double e = residuals[i];
    if (std::isfinite(e) && e >= 0.0 && e <= params_.max_residual_error) {
      valid_e.push_back(e);
      valid_idx.push_back(static_cast<int>(i));
    }
  }

  if (static_cast<int>(valid_e.size()) <= params_.min_valid_residual_errors) {
    result.valid = false;
    result.failure_probability = -1.0;
    const auto t1 = std::chrono::steady_clock::now();
    result.compute_time_ms =
      std::chrono::duration<double, std::milli>(t1 - t0).count();
    return result;
  }

  // Residual summary statistics over all valid residuals
  result.mean_residual =
    std::accumulate(valid_e.begin(), valid_e.end(), 0.0) / static_cast<double>(valid_e.size());
  {
    std::vector<double> sorted_e = valid_e;
    const size_t mid = sorted_e.size() / 2;
    std::nth_element(sorted_e.begin(), sorted_e.begin() + static_cast<long>(mid), sorted_e.end());
    result.median_residual = sorted_e[mid];
  }

  std::mt19937 rng(params_.rng_seed);

  std::vector<double> used_e;
  std::vector<int> used_idx;
  if (static_cast<int>(valid_e.size()) <= params_.max_residual_errors) {
    used_e = std::move(valid_e);
    used_idx = std::move(valid_idx);
  } else {
    // Deterministic Fisher-Yates subset selection up to max_residual_errors
    std::vector<int> perm(valid_e.size());
    std::iota(perm.begin(), perm.end(), 0);
    for (int i = 0; i < params_.max_residual_errors; ++i) {
      std::uniform_int_distribution<size_t> dist(static_cast<size_t>(i), perm.size() - 1);
      std::swap(perm[i], perm[dist(rng)]);
    }
    used_e.resize(params_.max_residual_errors);
    used_idx.resize(params_.max_residual_errors);
    for (int i = 0; i < params_.max_residual_errors; ++i) {
      used_e[i] = valid_e[perm[i]];
      used_idx[i] = valid_idx[perm[i]];
    }
  }

  const int k = static_cast<int>(used_e.size());
  result.num_used_points = k;
  result.used_indices = std::move(used_idx);

  // Step 1: Unary likelihood vectors
  std::vector<std::array<double, 3>> likelihoods(k);
  const double p_unk = calcUniform();
  for (int i = 0; i < k; ++i) {
    likelihoods[i][ALIGNED] = calcNormal(used_e[i]);
    likelihoods[i][MISALIGNED] = calcExponential(used_e[i]);
    likelihoods[i][UNKNOWN] = p_unk;
    normalizeVec3(likelihoods[i]);
  }

  // Step 2: Belief propagation (faithful port of NaokiAkai/als_ros MRFFailureDetector.h)
  std::vector<std::array<double, 3>> beliefs = likelihoods;
  int lbp_iters = 0;

  if (params_.use_fclv) {
    // All-pairs initialization pass (renormalizing after every multiplication avoids underflow)
    for (int i = 0; i < k; ++i) {
      for (int j = 0; j < k; ++j) {
        if (i == j) {
          continue;
        }
        const auto msg = transitionMessage(likelihoods[j]);
        beliefs[i] = hadamardVec3(beliefs[i], msg);
        normalizeVec3(beliefs[i]);
      }
      normalizeVec3(beliefs[i]);
    }

    // Asynchronous random-walk loopy belief propagation
    if (k > 1 && params_.max_lbp_iterations > 0) {
      std::uniform_int_distribution<int> node_dist(0, k - 1);
      std::uniform_int_distribution<int> other_dist(0, k - 2);
      int idx1 = node_dist(rng);
      std::array<double, 3> msg = likelihoods[idx1];
      double variation = 0.0;
      const int check_step = std::max(1, params_.max_lbp_iterations / 20);

      for (int iter = 0; iter < params_.max_lbp_iterations; ++iter) {
        int idx2 = other_dist(rng);
        if (idx2 >= idx1) {
          idx2 += 1;
        }
        msg = transitionMessage(msg);
        msg = hadamardVec3(likelihoods[idx2], msg);
        const auto prev = beliefs[idx2];
        beliefs[idx2] = hadamardVec3(beliefs[idx2], msg);
        normalizeVec3(beliefs[idx2]);
        variation += l2DiffVec3(beliefs[idx2], prev);
        lbp_iters = iter + 1;

        if (iter >= check_step && (iter % check_step) == 0) {
          if (variation < 1e-5) {
            break;
          }
          variation = 0.0;
        }
        msg = beliefs[idx2];
        idx1 = idx2;
      }
    }
  }

  result.lbp_iterations_run = lbp_iters;

  // Step 3: Expected class ratios and argmax classes
  double sum_mis = 0.0;
  double sum_unk = 0.0;
  result.classes.resize(k);
  for (int i = 0; i < k; ++i) {
    sum_mis += beliefs[i][MISALIGNED];
    sum_unk += beliefs[i][UNKNOWN];
    result.classes[i] = argmaxVec3(beliefs[i]);
  }
  const double expected_valid = static_cast<double>(k) - sum_unk;
  result.expected_unk_ratio = sum_unk / static_cast<double>(k);
  result.expected_mis_ratio = (expected_valid > 1e-9) ? (sum_mis / expected_valid) : 0.0;
  result.posteriors = std::move(beliefs);

  // Step 4: Monte Carlo sampling for P(MIS >= MIS_th || UNK >= UNK_th)
  std::uniform_real_distribution<double> u_dist(0.0, 1.0);
  int failure_cnt = 0;
  for (int s = 0; s < params_.sampling_num; ++s) {
    int misaligned_num = 0;
    int valid_num = 0;
    for (int j = 0; j < k; ++j) {
      const double dart = u_dist(rng);
      const double p_aligned = result.posteriors[j][ALIGNED];
      const double p_valid = p_aligned + result.posteriors[j][MISALIGNED];
      if (dart > p_valid) {
        continue;
      }
      ++valid_num;
      if (dart > p_aligned) {
        ++misaligned_num;
      }
    }
    const double unknown_ratio =
      static_cast<double>(k - valid_num) / static_cast<double>(k);
    const double misalignment_ratio =
      (valid_num > 0) ? (static_cast<double>(misaligned_num) / static_cast<double>(valid_num)) : 0.0;

    if ((valid_num > 0 && misalignment_ratio >= params_.misalignment_ratio_threshold) ||
        unknown_ratio >= params_.unknown_ratio_threshold) {
      ++failure_cnt;
    }
  }

  result.failure_probability =
    static_cast<double>(failure_cnt) / static_cast<double>(params_.sampling_num);
  result.is_failed = (result.failure_probability > params_.failure_prob_threshold);
  result.valid = true;

  const auto t1 = std::chrono::steady_clock::now();
  result.compute_time_ms =
    std::chrono::duration<double, std::milli>(t1 - t0).count();
  return result;
}

}  // namespace hbot_mrf
