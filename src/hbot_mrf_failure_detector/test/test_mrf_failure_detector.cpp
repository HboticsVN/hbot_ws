#include <cmath>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "hbot_mrf_failure_detector/distance_field.hpp"
#include "hbot_mrf_failure_detector/mrf_failure_detector.hpp"
#include "hbot_mrf_failure_detector/scan_utils.hpp"
#include "hbot_mrf_failure_detector/temporal_reliability_filter.hpp"

using hbot_mrf::DistanceField;
using hbot_mrf::MRFFailureDetector;
using hbot_mrf::MRFParams;
using hbot_mrf::Point2D;
using hbot_mrf::Pose2D;

TEST(DistanceFieldTest, SyntheticBoxWallDistances) {
  // 100x100 grid at 0.05 m/px, origin (-2.5, -2.5). Single vertical wall at gx=50 (x in [0.0, 0.05]).
  const int w = 100;
  const int h = 100;
  const double res = 0.05;
  std::vector<int8_t> data(w * h, 0);
  for (int gy = 0; gy < h; ++gy) {
    data[gy * w + 50] = 100;
  }

  DistanceField df;
  df.loadFromGrid(w, h, res, -2.5, -2.5, data, 65);
  ASSERT_TRUE(df.isReady());

  EXPECT_NEAR(df.query(0.02, 0.0, 0.6), 0.0, 1e-4);
  EXPECT_NEAR(df.query(0.22, 0.0, 0.6), 0.20, 0.051);
  EXPECT_NEAR(df.query(-0.33, 0.0, 0.6), 0.35, 0.051);
  // Clamped above max_dist
  EXPECT_DOUBLE_EQ(df.query(1.5, 0.0, 0.6), 0.6);
  // Out of bounds returns max_dist
  EXPECT_DOUBLE_EQ(df.query(100.0, 0.0, 0.6), 0.6);
}

TEST(ScanUtilsTest, LaserOffsetAndVoxelDeterminism) {
  // Single forward beam of range 1.0 m at angle 0.0
  std::vector<float> ranges = {1.0f, std::numeric_limits<float>::infinity(), 0.05f, 9.0f};
  auto base_pts = hbot_mrf::laserScanToBasePoints(ranges, 0.0, 0.1, 0.12, 8.0, 0.0425, 0.0, 0.0);
  ASSERT_EQ(base_pts.size(), 1u);
  EXPECT_NEAR(base_pts[0].x, 1.0425, 1e-6);
  EXPECT_NEAR(base_pts[0].y, 0.0, 1e-6);

  // Rotate base by 90 deg CCW and translate (1, 2)
  auto map_pts = hbot_mrf::transformPoints(base_pts, Pose2D{1.0, 2.0, M_PI / 2.0});
  ASSERT_EQ(map_pts.size(), 1u);
  EXPECT_NEAR(map_pts[0].x, 1.0, 1e-6);
  EXPECT_NEAR(map_pts[0].y, 3.0425, 1e-6);

  // Deterministic voxel downsampling
  std::vector<Point2D> dense = {{0.01, 0.01}, {0.03, 0.03}, {0.25, 0.25}, {0.27, 0.27}};
  auto ds1 = hbot_mrf::voxelGridDownsample(dense, 0.10);
  auto ds2 = hbot_mrf::voxelGridDownsample(dense, 0.10);
  ASSERT_EQ(ds1.size(), 2u);
  ASSERT_EQ(ds2.size(), 2u);
  EXPECT_DOUBLE_EQ(ds1[0].x, ds2[0].x);
  EXPECT_DOUBLE_EQ(ds1[1].y, ds2[1].y);
  EXPECT_NEAR(ds1[0].x, 0.02, 1e-6);
  EXPECT_NEAR(ds1[1].x, 0.26, 1e-6);
}

TEST(MRFFailureDetectorTest, SyntheticCasesAndDeterminism) {
  std::mt19937 rng(7);
  std::normal_distribution<double> aligned_noise(0.0, 0.02);
  std::uniform_real_distribution<double> unk_dist(0.40, 0.60);
  std::uniform_real_distribution<double> shift_dist(0.08, 0.20);

  // 1. Pure aligned
  std::vector<double> e_aligned(80);
  for (auto& e : e_aligned) e = std::min(0.6, std::abs(aligned_noise(rng)));

  // 2. Aligned + 30% unknown
  std::vector<double> e_unk(80);
  for (int i = 0; i < 56; ++i) e_unk[i] = std::min(0.6, std::abs(aligned_noise(rng)));
  for (int i = 56; i < 80; ++i) e_unk[i] = unk_dist(rng);

  // 2b. Aligned + 55% unknown (regression test for heavy-clutter false alarm fix)
  std::vector<double> e_heavy_unk(80);
  for (int i = 0; i < 36; ++i) e_heavy_unk[i] = std::min(0.6, std::abs(aligned_noise(rng)));
  for (int i = 36; i < 80; ++i) e_heavy_unk[i] = unk_dist(rng);

  // 3. Small shift (~0.15 m)
  std::vector<double> e_shift(80);
  for (auto& e : e_shift) e = shift_dist(rng);

  // 4. Huge shift (saturated at e_max = 0.6)
  std::vector<double> e_huge(80, 0.6);

  // Default uses balanced neutral-unknown transition matrix (row 3 = 0.2)
  MRFParams p_als;
  p_als.unknown_ratio_threshold = 0.70;
  MRFFailureDetector det_als(p_als);

  const auto r1 = det_als.detect(e_aligned);
  ASSERT_TRUE(r1.valid);
  EXPECT_LT(r1.failure_probability, 0.05);

  const auto r1_repeat = det_als.detect(e_aligned);
  EXPECT_DOUBLE_EQ(r1.failure_probability, r1_repeat.failure_probability);

  const auto r2 = det_als.detect(e_unk);
  ASSERT_TRUE(r2.valid);
  EXPECT_LT(r2.failure_probability, 0.05);

  const auto r2_heavy = det_als.detect(e_heavy_unk);
  ASSERT_TRUE(r2_heavy.valid);
  EXPECT_LT(r2_heavy.failure_probability, 0.05);

  // Original als_ros row 3 (1/3) preserves ~30% expected unknown ratio on moderate clutter
  MRFParams p_orig;
  p_orig.transition_prob_mat = {
    0.8, 0.0, 0.2,
    0.0, 0.8, 0.2,
    1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0
  };
  MRFFailureDetector det_orig(p_orig);
  const auto r2_orig = det_orig.detect(e_unk);
  ASSERT_TRUE(r2_orig.valid);
  EXPECT_LT(r2_orig.failure_probability, 0.05);
  EXPECT_NEAR(r2_orig.expected_unk_ratio, 0.30, 0.08);

  const auto r3 = det_als.detect(e_shift);
  ASSERT_TRUE(r3.valid);
  EXPECT_GT(r3.failure_probability, 0.95);

  const auto r4_als = det_als.detect(e_huge);
  ASSERT_TRUE(r4_als.valid);
  EXPECT_GT(r4_als.failure_probability, 0.95);

  // Pure RA-L 2019 MIS-only rule misses saturated huge offsets (known limitation)
  MRFParams p_paper;
  p_paper.unknown_ratio_threshold = 1.01;
  MRFFailureDetector det_paper(p_paper);
  const auto r4_paper = det_paper.detect(e_huge);
  ASSERT_TRUE(r4_paper.valid);
  EXPECT_TRUE(std::isfinite(r4_paper.failure_probability));
  EXPECT_LT(r4_paper.failure_probability, 0.05);

  // Too few residuals returns invalid cleanly
  const auto r_few = det_als.detect({0.01, 0.02, 0.03});
  EXPECT_FALSE(r_few.valid);
  EXPECT_DOUBLE_EQ(r_few.failure_probability, -1.0);
}

TEST(TemporalReliabilityFilterTest, TransientRejectionFailureAndRecovery) {
  hbot_mrf::TemporalFilterParams p;
  p.initial_reliability = 0.95;
  p.sensor_tpr = 0.85;
  p.sensor_fpr = 0.15;
  p.fail_threshold = 0.30;
  p.recover_threshold = 0.70;
  hbot_mrf::TemporalReliabilityFilter f(p);

  // Warm up cleanly
  auto s = f.update(0.0, 0.0, 0.0);
  EXPECT_GT(s.reliability, 0.95);
  EXPECT_FALSE(s.is_failed);

  // Absorbs 1-frame and 2-frame transient failure spikes
  s = f.update(1.0, 0.0, 0.0);
  EXPECT_FALSE(s.is_failed);
  EXPECT_EQ(s.consecutive_fail_obs, 1);

  s = f.update(1.0, 0.0, 0.0);
  EXPECT_FALSE(s.is_failed);
  EXPECT_EQ(s.consecutive_fail_obs, 2);

  // 3rd consecutive failure triggers latch
  s = f.update(1.0, 0.0, 0.0);
  EXPECT_TRUE(s.is_failed);
  EXPECT_LT(s.reliability, p.fail_threshold);

  // Recovery after clean aligned frames
  for (int i = 0; i < 4; ++i) {
    s = f.update(0.0, 0.0, 0.0);
  }
  EXPECT_FALSE(s.is_failed);
  EXPECT_GT(s.reliability, p.recover_threshold);
}

TEST(TemporalReliabilityFilterTest, MotionDecayAcceleratesUncertainty) {
  hbot_mrf::TemporalReliabilityFilter f_still;
  hbot_mrf::TemporalReliabilityFilter f_move;

  auto s_still = f_still.update(0.5, 0.0, 0.0);
  auto s_move = f_move.update(0.5, 1.0, 0.5);
  EXPECT_LT(s_move.predicted_reliability, s_still.predicted_reliability);
  EXPECT_LT(s_move.reliability, s_still.reliability);
}
