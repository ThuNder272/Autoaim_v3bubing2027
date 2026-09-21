#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

#include "outpost_direction_estimator.hpp"

namespace auto_aim
{
namespace
{
OutpostConfig test_config()
{
  OutpostConfig cfg;
  cfg.direction_window_frames = 8;
  cfg.direction_compare_interval = 2;
  cfg.stable_angle_threshold_rad = 0.005;
  cfg.jump_angle_threshold_rad = 0.4;
  cfg.min_valid_votes = 5;
  cfg.winner_ratio = 0.60;
  cfg.validate();
  return cfg;
}

OutpostDirection feed(OutpostDirectionEstimator & estimator, double start, double step)
{
  OutpostDirection result = OutpostDirection::unknown;
  for (int i = 0; i < 8; ++i) {
    result = estimator.observe(std::remainder(start + i * step, 2.0 * std::numbers::pi));
  }
  return result;
}
}  // namespace

TEST(OutpostDirection, IncreasingYawIsCounterClockwise)
{
  OutpostDirectionEstimator estimator(test_config());
  EXPECT_EQ(feed(estimator, 0.0, 0.03), OutpostDirection::counter_clockwise);
}

TEST(OutpostDirection, DecreasingYawIsClockwise)
{
  OutpostDirectionEstimator estimator(test_config());
  EXPECT_EQ(feed(estimator, 0.0, -0.03), OutpostDirection::clockwise);
}

TEST(OutpostDirection, StableYawIsStable)
{
  OutpostDirectionEstimator estimator(test_config());
  EXPECT_EQ(feed(estimator, 0.2, 0.0005), OutpostDirection::stable);
}

TEST(OutpostDirection, WrapAroundKeepsDirection)
{
  OutpostDirectionEstimator estimator(test_config());
  EXPECT_EQ(feed(estimator, 3.10, 0.03), OutpostDirection::counter_clockwise);
}

TEST(OutpostDirection, JumpAndNonFiniteSamplesDoNotVote)
{
  auto cfg = test_config();
  cfg.min_valid_votes = 6;
  OutpostDirectionEstimator estimator(cfg);
  for (double yaw : {0.0, 0.03, 1.5, 0.09, std::numeric_limits<double>::quiet_NaN(),
                     0.15, 0.18, 0.21, 0.24}) {
    estimator.observe(yaw);
  }
  EXPECT_EQ(estimator.direction(), OutpostDirection::unknown);
}

TEST(OutpostDirection, WeakWinnerRemainsUnknown)
{
  auto cfg = test_config();
  cfg.winner_ratio = 0.80;
  OutpostDirectionEstimator estimator(cfg);
  for (double yaw : {0.0, 0.0, 0.02, 0.02, 0.04, 0.04, 0.04, 0.04}) {
    estimator.observe(yaw);
  }
  EXPECT_EQ(estimator.direction(), OutpostDirection::unknown);
}

TEST(OutpostDirection, ResetDropsConfirmedDirection)
{
  OutpostDirectionEstimator estimator(test_config());
  ASSERT_EQ(feed(estimator, 0.0, -0.03), OutpostDirection::clockwise);
  estimator.reset();
  EXPECT_EQ(estimator.direction(), OutpostDirection::unknown);
}

TEST(OutpostDirection, ResetClearsMidWindowSamples)
{
  OutpostDirectionEstimator estimator(test_config());
  for (double yaw : {0.0, 0.03, 0.06, 0.09}) {
    estimator.observe(yaw);
  }
  ASSERT_EQ(estimator.direction(), OutpostDirection::unknown);
  estimator.reset();
  EXPECT_EQ(feed(estimator, 0.0, -0.03), OutpostDirection::clockwise);
}

TEST(OutpostConfig, RejectsImpossibleVoteCount)
{
  auto cfg = test_config();
  cfg.min_valid_votes = 7;
  EXPECT_THROW(cfg.validate(), std::invalid_argument);
}
}  // namespace auto_aim
