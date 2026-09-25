#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>

#include "V3AimControl.h"
#include "tracking/absolute_aim_reference.hpp"

namespace
{
using Clock = std::chrono::steady_clock;

auto_aim::AimTrajectory samples(double y0, double y1, double y2,
                                double p0 = 0.0, double p1 = 0.0, double p2 = 0.0)
{
  auto_aim::AimTrajectory result;
  const double yaw[] = {y0, y1, y2};
  const double pitch[] = {p0, p1, p2};
  for (int i = 0; i < 3; ++i) {
    result.samples[i].valid = true;
    result.samples[i].armor_id = 0;
    result.samples[i].yaw = yaw[i];
    result.samples[i].pitch = pitch[i];
  }
  return result;
}

sf2::tracking::TrajectoryReferenceContext context(Clock::time_point time = Clock::time_point{})
{
  sf2::tracking::TrajectoryReferenceContext ctx;
  ctx.pose_epoch = 7;
  ctx.reference_time_ec_us = 1000;
  ctx.frame_time = time;
  ctx.target_id = 3;
  ctx.time_sync_valid = true;
  ctx.enable_velocity = true;
  ctx.enable_acceleration = true;
  ctx.fire_request = true;
  return ctx;
}

sf2::tracking::AngularDerivativeConfig config()
{
  return {10.0, 10.0, 100.0};
}
}  // namespace

TEST(AbsoluteAimTrajectory, ConstantYawRateHasZeroAcceleration)
{
  sf2::tracking::AngularDerivativeFilter filter(config());
  const auto result = filter.make_reference(samples(0.0, 0.01, 0.02), context());
  EXPECT_TRUE(result.velocity_valid);
  EXPECT_TRUE(result.acceleration_valid);
  EXPECT_NEAR(result.yaw_rate_rad_s, 1.0, 1e-9);
  EXPECT_NEAR(result.yaw_acceleration_rad_s2, 0.0, 1e-9);
}

TEST(AbsoluteAimTrajectory, ConstantYawAccelerationHasExpectedInitialRate)
{
  sf2::tracking::AngularDerivativeFilter filter(config());
  const auto result = filter.make_reference(samples(0.0, 0.0101, 0.0204), context());
  EXPECT_NEAR(result.yaw_rate_rad_s, 1.0, 1e-9);
  EXPECT_NEAR(result.yaw_acceleration_rad_s2, 2.0, 1e-9);
}

TEST(AbsoluteAimTrajectory, YawWrapDoesNotSpikeRate)
{
  sf2::tracking::AngularDerivativeFilter filter(config());
  const double pi = std::acos(-1.0);
  const auto result = filter.make_reference(samples(pi - 0.01, -pi, -pi + 0.01), context());
  EXPECT_TRUE(result.velocity_valid);
  EXPECT_NEAR(result.yaw_rate_rad_s, 1.0, 1e-9);
  EXPECT_NEAR(result.yaw_acceleration_rad_s2, 0.0, 1e-9);
}

TEST(AbsoluteAimTrajectory, ConstantRangeHorizontalArcDoesNotCreatePitchRate)
{
  sf2::tracking::AngularDerivativeFilter filter(config());
  const auto result = filter.make_reference(samples(0.0, 0.01, 0.02, 0.2, 0.2, 0.2), context());
  EXPECT_TRUE(result.velocity_valid);
  EXPECT_NEAR(result.pitch_down_rate_rad_s, 0.0, 1e-9);
  EXPECT_NEAR(result.pitch_down_rad, -0.2, 1e-9);
}

TEST(AbsoluteAimTrajectory, FixedTargetKeepsZeroAbsoluteAngleAndDerivatives)
{
  sf2::tracking::AngularDerivativeFilter filter(config());
  const auto result = filter.make_reference(samples(0.0, 0.0, 0.0), context());
  EXPECT_TRUE(result.target_valid);
  EXPECT_TRUE(result.velocity_valid);
  EXPECT_TRUE(result.acceleration_valid);
  EXPECT_DOUBLE_EQ(result.yaw_rad, 0.0);
  EXPECT_DOUBLE_EQ(result.yaw_rate_rad_s, 0.0);
  EXPECT_DOUBLE_EQ(result.yaw_acceleration_rad_s2, 0.0);
}

TEST(AbsoluteAimTrajectory, InvalidFutureBallisticSampleClearsDerivativeFlags)
{
  sf2::tracking::AngularDerivativeFilter filter(config());
  auto trajectory = samples(0.0, 0.01, 0.02);
  trajectory.samples[2].valid = false;
  const auto result = filter.make_reference(trajectory, context());
  EXPECT_TRUE(result.target_valid);
  EXPECT_FALSE(result.velocity_valid);
  EXPECT_FALSE(result.acceleration_valid);
  EXPECT_FALSE(result.fire_request);
  EXPECT_DOUBLE_EQ(result.yaw_rate_rad_s, 0.0);
  EXPECT_EQ(filter.velocity_reason(), sf2::tracking::DerivativeReason::invalid_ballistic);
}

TEST(AbsoluteAimTrajectory, InvalidCurrentBallisticSampleKeepsWireAnglesFinite)
{
  sf2::tracking::AngularDerivativeFilter filter(config());
  auto trajectory = samples(0.0, 0.01, 0.02);
  trajectory.samples[0].valid = false;
  trajectory.samples[0].yaw = std::numeric_limits<double>::quiet_NaN();
  const auto result = filter.make_reference(trajectory, context());
  EXPECT_FALSE(result.target_valid);
  EXPECT_FALSE(result.fire_request);
  EXPECT_FALSE(result.velocity_valid);
  EXPECT_TRUE(std::isfinite(result.yaw_rad));
  EXPECT_DOUBLE_EQ(result.yaw_rad, 0.0);
}

TEST(AbsoluteAimTrajectory, AccelerationLimitKeepsVelocityIndependent)
{
  sf2::tracking::AngularDerivativeFilter filter({10.0, 1.0, 100.0});
  const auto result = filter.make_reference(samples(0.0, 0.0101, 0.0204), context());
  EXPECT_TRUE(result.velocity_valid);
  EXPECT_FALSE(result.acceleration_valid);
  EXPECT_NEAR(result.yaw_rate_rad_s, 1.0, 1e-9);
  EXPECT_NEAR(result.yaw_acceleration_rad_s2, 1.0, 1e-9);
  EXPECT_EQ(filter.acceleration_reason(), sf2::tracking::DerivativeReason::acceleration_limit);
}

TEST(AbsoluteAimTrajectory, AccelerationClampStillFiltersValidVelocity)
{
  sf2::tracking::AngularDerivativeFilter filter({10.0, 1.0, 1.0});
  const auto t0 = Clock::time_point{};
  filter.make_reference(samples(0.0, 0.0, 0.0), context(t0));
  const auto second = filter.make_reference(
    samples(0.0, 0.0101, 0.0204), context(t0 + std::chrono::milliseconds(10)));
  EXPECT_TRUE(second.velocity_valid);
  EXPECT_FALSE(second.acceleration_valid);
  EXPECT_FALSE(second.fire_request);
  EXPECT_GT(second.yaw_rate_rad_s, 0.0);
  EXPECT_LT(second.yaw_rate_rad_s, 0.2);
  EXPECT_EQ(filter.acceleration_reason(), sf2::tracking::DerivativeReason::acceleration_limit);
  const auto third = filter.make_reference(
    samples(0.0, 0.01, 0.02), context(t0 + std::chrono::milliseconds(20)));
  EXPECT_TRUE(third.velocity_valid);
  EXPECT_TRUE(third.acceleration_valid);
  EXPECT_GT(third.yaw_rate_rad_s, second.yaw_rate_rad_s);
  EXPECT_LT(third.yaw_rate_rad_s, 0.3);
}

TEST(AbsoluteAimTrajectory, RateLimitClearsBothValidityFlags)
{
  sf2::tracking::AngularDerivativeFilter filter({0.5, 10.0, 100.0});
  const auto result = filter.make_reference(samples(0.0, 0.01, 0.02), context());
  EXPECT_FALSE(result.velocity_valid);
  EXPECT_FALSE(result.acceleration_valid);
  EXPECT_NEAR(result.yaw_rate_rad_s, 0.5, 1e-9);
  EXPECT_EQ(filter.velocity_reason(), sf2::tracking::DerivativeReason::rate_limit);
}

TEST(AbsoluteAimTrajectory, FilterCannotHideOutOfRangeRawRate)
{
  sf2::tracking::AngularDerivativeFilter filter({1.0, 100.0, 1.0});
  const auto t0 = Clock::time_point{};
  filter.make_reference(samples(0.0, 0.0, 0.0), context(t0));
  const auto spike = filter.make_reference(
    samples(0.0, 0.05, 0.10), context(t0 + std::chrono::milliseconds(10)));
  EXPECT_FALSE(spike.velocity_valid);
  EXPECT_FALSE(spike.acceleration_valid);
  EXPECT_FALSE(spike.fire_request);
  EXPECT_EQ(filter.velocity_reason(), sf2::tracking::DerivativeReason::rate_limit);
}

TEST(AbsoluteAimTrajectory, MeasuredFrameIntervalFiltersDerivativeOnly)
{
  sf2::tracking::AngularDerivativeFilter filter({10.0, 10.0, 10.0});
  const auto t0 = Clock::time_point{};
  filter.make_reference(samples(0.0, 0.0, 0.0), context(t0));
  const auto second = filter.make_reference(
    samples(0.4, 0.41, 0.42), context(t0 + std::chrono::milliseconds(10)));
  EXPECT_NEAR(second.yaw_rad, 0.4, 1e-9);
  EXPECT_GT(second.yaw_rate_rad_s, 0.0);
  EXPECT_LT(second.yaw_rate_rad_s, 1.0);
  const auto third = filter.make_reference(
    samples(0.4, 0.41, 0.42), context(t0 + std::chrono::milliseconds(30)));
  EXPECT_GT(third.yaw_rate_rad_s, second.yaw_rate_rad_s);
}

TEST(AbsoluteAimTrajectory, TargetAndEpochSwitchResetFilterHistory)
{
  sf2::tracking::AngularDerivativeFilter filter({10.0, 10.0, 1.0});
  const auto t0 = Clock::time_point{};
  filter.make_reference(samples(0.0, 0.0, 0.0), context(t0));
  auto switched = context(t0 + std::chrono::milliseconds(10));
  switched.target_id = 4;
  const auto target = filter.make_reference(samples(0.0, 0.01, 0.02), switched);
  EXPECT_NEAR(target.yaw_rate_rad_s, 1.0, 1e-9);
  switched.pose_epoch = 8;
  switched.frame_time += std::chrono::milliseconds(10);
  const auto epoch = filter.make_reference(samples(0.0, -0.01, -0.02), switched);
  EXPECT_NEAR(epoch.yaw_rate_rad_s, -1.0, 1e-9);
}

TEST(AbsoluteAimTrajectory, FrameGapAndTimeSyncLossResetFilter)
{
  sf2::tracking::AngularDerivativeFilter filter({10.0, 10.0, 1.0});
  const auto t0 = Clock::time_point{};
  filter.make_reference(samples(0.0, 0.0, 0.0), context(t0));
  const auto gap = filter.make_reference(
    samples(0.0, 0.01, 0.02), context(t0 + std::chrono::milliseconds(51)));
  EXPECT_NEAR(gap.yaw_rate_rad_s, 1.0, 1e-9);
  auto lost = context(t0 + std::chrono::milliseconds(61));
  lost.time_sync_valid = false;
  const auto no_sync = filter.make_reference(samples(0.0, 0.01, 0.02), lost);
  EXPECT_FALSE(no_sync.velocity_valid);
  EXPECT_FALSE(no_sync.fire_request);
  EXPECT_EQ(filter.velocity_reason(), sf2::tracking::DerivativeReason::time_sync_lost);
  const auto restored = filter.make_reference(
    samples(0.0, -0.01, -0.02), context(t0 + std::chrono::milliseconds(71)));
  EXPECT_NEAR(restored.yaw_rate_rad_s, -1.0, 1e-9);
}

TEST(AbsoluteAimTrajectory, StageGatesKeepDerivativeFlagsOff)
{
  sf2::tracking::AngularDerivativeFilter filter(config());
  auto ctx = context();
  ctx.enable_velocity = false;
  ctx.enable_acceleration = false;
  const auto result = filter.make_reference(samples(0.0, 0.01, 0.02), ctx);
  EXPECT_TRUE(result.target_valid);
  EXPECT_FALSE(result.velocity_valid);
  EXPECT_FALSE(result.acceleration_valid);
  EXPECT_EQ(filter.velocity_reason(), sf2::tracking::DerivativeReason::disabled);
  EXPECT_DOUBLE_EQ(result.yaw_rate_rad_s, 0.0);
  EXPECT_DOUBLE_EQ(result.yaw_acceleration_rad_s2, 0.0);
}

TEST(AbsoluteAimTrajectory, AimerSolvesThreeBallisticsFromSameTargetState)
{
  const auto path = std::filesystem::temp_directory_path() /
    "sf2_task18_aimer_trajectory.yaml";
  {
    std::ofstream output(path);
    output << "yaw_offset: 0\n"
              "pitch_offset: 0\n"
              "comming_angle: 60\n"
              "leaving_angle: 30\n"
              "high_speed_delay_time: 0\n"
              "low_speed_delay_time: 0\n"
              "decision_speed: 2\n";
  }
  auto_aim::Aimer aimer(path.string());
  std::filesystem::remove(path);
  auto_aim::Target target(3.0, 0.0, 0.2, 0.1);
  target.jumped = false;
  target.last_id = 0;
  aimer.aim({target}, Clock::time_point{}, 23.0, false);

  const auto * trajectory = aimer.trajectory_for_armor(0);
  ASSERT_NE(trajectory, nullptr);
  EXPECT_TRUE(trajectory->samples[0].valid);
  EXPECT_TRUE(trajectory->samples[1].valid);
  EXPECT_TRUE(trajectory->samples[2].valid);
  EXPECT_NEAR(trajectory->samples[0].yaw, trajectory->samples[1].yaw, 1e-9);
  EXPECT_NEAR(trajectory->samples[1].pitch, trajectory->samples[2].pitch, 1e-9);
  EXPECT_NEAR(trajectory->samples[0].yaw, aimer.debug_candidate_points.front().yaw, 1e-9);
}

TEST(AbsoluteAimTrajectory, CircularWorldTargetChangesYawWithoutChangingPitch)
{
  const auto path = std::filesystem::temp_directory_path() /
    "sf2_task18_aimer_circle.yaml";
  {
    std::ofstream output(path);
    output << "yaw_offset: 0\n"
              "pitch_offset: 0\n"
              "comming_angle: 60\n"
              "leaving_angle: 30\n"
              "high_speed_delay_time: 0\n"
              "low_speed_delay_time: 0\n"
              "decision_speed: 2\n";
  }
  auto_aim::Aimer aimer(path.string());
  std::filesystem::remove(path);
  auto_aim::Target target(0.0, 1.0, 3.0, 0.1);
  target.jumped = false;
  target.last_id = 0;
  aimer.aim({target}, Clock::time_point{}, 23.0, false);
  const auto * trajectory = aimer.trajectory_for_armor(0);
  ASSERT_NE(trajectory, nullptr);
  ASSERT_TRUE(trajectory->samples[2].valid);
  sf2::tracking::AngularDerivativeFilter filter(config());
  const auto reference = filter.make_reference(*trajectory, context());
  EXPECT_TRUE(reference.velocity_valid);
  EXPECT_GT(std::abs(reference.yaw_rate_rad_s), 0.5);
  EXPECT_NEAR(reference.pitch_down_rate_rad_s, 0.0, 1e-6);
}

TEST(AbsoluteAimTrajectory, DelayedFrameUsesCatchUpEpochForECEvaluatedAngle)
{
  const auto path = std::filesystem::temp_directory_path() /
    "sf2_task18_reference_epoch.yaml";
  {
    std::ofstream output(path);
    output << "yaw_offset: 0\n"
              "pitch_offset: 0\n"
              "comming_angle: 60\n"
              "leaving_angle: 30\n"
              "high_speed_delay_time: 0.008\n"
              "low_speed_delay_time: 0.008\n"
              "decision_speed: 2\n";
  }
  auto_aim::Aimer aimer(path.string());
  std::filesystem::remove(path);
  auto_aim::Target target(3.0, 1.0, 1.0, 0.1);
  target.jumped = false;
  target.last_id = 0;
  const auto frame_time = Clock::time_point{};
  // An old frame exercises the bounded 50 ms wall-clock catch-up path.
  aimer.aim({target}, frame_time, 23.0, true);
  const auto * trajectory = aimer.trajectory_for_armor(0);
  ASSERT_NE(trajectory, nullptr);
  EXPECT_EQ(trajectory->reference_epoch, frame_time + std::chrono::milliseconds(50));
  EXPECT_EQ(trajectory->sample_time, frame_time + std::chrono::milliseconds(58));

  sf2::tracking::AngularDerivativeFilter filter(config());
  auto ctx = context(frame_time);
  ctx.reference_time_ec_us = 1'050'000;
  ctx.enable_acceleration = false;
  ctx.fire_request = false;
  const auto reference = filter.make_reference(*trajectory, ctx);
  ASSERT_TRUE(reference.velocity_valid);
  EXPECT_GT(std::abs(reference.yaw_rate_rad_s), 0.1);

  v3_aim_control_t controller{};
  v3_aim_control_init(&controller);
  auto ec_config = v3_aim_control_default_config();
  v3_aim_control_limits_t limits{};
  v3_aim_world_snapshot_t attitude{};
  attitude.valid = true;
  attitude.pose_epoch = 7;
  attitude.q_aim_world_from_gimbal.w = 1.0F;
  v3_reference_input_t input{};
  input.available = true;
  input.pose_epoch = 7;
  input.sequence = 1;
  input.received_at_us = 1'068'000;
  input.reference_time_ec_us = reference.reference_time_ec_us;
  input.control_enable = true;
  input.target_valid = true;
  input.time_sync_valid = true;
  input.velocity_valid = true;
  input.yaw_ref_rad = static_cast<float>(reference.yaw_rad);
  input.pitch_ref_rad = static_cast<float>(reference.pitch_down_rad);
  input.yaw_rate_ref_rad_s = static_cast<float>(reference.yaw_rate_rad_s);
  input.pitch_rate_ref_rad_s = static_cast<float>(reference.pitch_down_rate_rad_s);
  const auto output = v3_aim_control_step(
    &controller, &input, &attitude, &limits, 1'070'000, 0.002F, &ec_config);
  ASSERT_EQ(output.mode, V3_CONTROL_AUTO_TRACK);
  EXPECT_NEAR(
    output.yaw_angle_set_rad,
    reference.yaw_rad + reference.yaw_rate_rad_s * 0.020,
    1e-4);
  EXPECT_GT(
    std::abs(output.yaw_angle_set_rad -
      (reference.yaw_rad + reference.yaw_rate_rad_s * 0.070)),
    1e-2);
}
