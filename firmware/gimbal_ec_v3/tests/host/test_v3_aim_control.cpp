#include "V3AimControl.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

namespace {

constexpr float kPi = 3.14159265358979323846F;
constexpr float kDeg = kPi / 180.0F;
constexpr std::uint32_t kNowUs = 1'000'000U;

class V3AimControlTest : public ::testing::Test {
 protected:
  void SetUp() override
  {
    config_ = v3_aim_control_default_config();
    limits_ = {};
    limits_.safety_fire_permitted = true;
    attitude_ = {};
    attitude_.pose_epoch = 7U;
    attitude_.valid = true;
    attitude_.q_aim_world_from_gimbal.w = 1.0F;
    v3_aim_control_init(&controller_);
  }

  static v3_reference_input_t valid_reference()
  {
    v3_reference_input_t reference{};
    reference.available = true;
    reference.pose_epoch = 7U;
    reference.sequence = 11U;
    reference.received_at_us = kNowUs - 10'000U;
    reference.reference_time_ec_us = kNowUs;
    reference.control_enable = true;
    reference.target_valid = true;
    reference.fire_request = true;
    reference.velocity_valid = true;
    reference.acceleration_valid = true;
    reference.time_sync_valid = true;
    return reference;
  }

  v3_aim_control_output_t run(
    v3_reference_input_t reference,
    std::uint32_t age_ms = 10U,
    float dt_s = 0.002F,
    std::uint32_t now_us = kNowUs)
  {
    reference.received_at_us = now_us - age_ms * 1000U;
    return v3_aim_control_step(
      &controller_, &reference, &attitude_, &limits_,
      now_us, dt_s, &config_);
  }

  v3_aim_control_t controller_{};
  v3_aim_control_config_t config_{};
  v3_aim_control_limits_t limits_{};
  v3_aim_world_snapshot_t attitude_{};
};

void expect_numeric_fault(const v3_aim_control_output_t &output)
{
  EXPECT_EQ(output.mode, V3_CONTROL_FAULT);
  EXPECT_NE(output.fault_flags & V3_CONTROL_FAULT_NUMERIC, 0U);
  EXPECT_FALSE(output.fire_output);
  EXPECT_FLOAT_EQ(output.yaw_current_request_normalized, 0.0F);
  EXPECT_FLOAT_EQ(output.pitch_torque_request_normalized, 0.0F);
  EXPECT_FLOAT_EQ(output.yaw_rate_request_rad_s, 0.0F);
  EXPECT_FLOAT_EQ(output.pitch_velocity_request_rad_s, 0.0F);
  EXPECT_TRUE(std::isfinite(output.yaw_pid.p));
  EXPECT_TRUE(std::isfinite(output.yaw_pid.i));
  EXPECT_TRUE(std::isfinite(output.yaw_pid.d));
  EXPECT_TRUE(std::isfinite(output.pitch_pid.p));
  EXPECT_TRUE(std::isfinite(output.pitch_pid.i));
  EXPECT_TRUE(std::isfinite(output.pitch_pid.d));
  EXPECT_GE(output.telemetry.yaw_output_permille, -1000);
  EXPECT_LE(output.telemetry.yaw_output_permille, 1000);
  EXPECT_GE(output.telemetry.pitch_output_permille, -1000);
  EXPECT_LE(output.telemetry.pitch_output_permille, 1000);
}

TEST_F(V3AimControlTest, SelectsManualHoldTrackAndEpochMismatchModes)
{
  auto reference = valid_reference();
  reference.control_enable = false;
  EXPECT_EQ(run(reference).mode, V3_CONTROL_MANUAL_OR_IDLE);

  reference = valid_reference();
  reference.target_valid = false;
  EXPECT_EQ(run(reference).mode, V3_CONTROL_AUTO_HOLD);

  reference = valid_reference();
  EXPECT_EQ(run(reference).mode, V3_CONTROL_AUTO_TRACK);

  reference.pose_epoch++;
  const auto mismatch = run(reference);
  EXPECT_EQ(mismatch.mode, V3_CONTROL_AUTO_HOLD);
  EXPECT_NE(
    mismatch.status_flags & V3_STATUS_POSE_EPOCH_MISMATCH, 0U);
  EXPECT_FALSE(mismatch.fire_output);
}

TEST_F(V3AimControlTest, ReceiveAgeDrivesBothWatchdogThresholds)
{
  auto reference = valid_reference();
  reference.reference_time_ec_us = kNowUs - 20'000U;

  const auto fresh = run(reference, 50U);
  EXPECT_EQ(fresh.mode, V3_CONTROL_AUTO_TRACK);
  EXPECT_EQ(fresh.status_flags & V3_STATUS_WATCHDOG_HOLD, 0U);

  const auto holding = run(reference, 60U);
  EXPECT_EQ(holding.mode, V3_CONTROL_AUTO_HOLD);
  EXPECT_NE(holding.status_flags & V3_STATUS_WATCHDOG_HOLD, 0U);
  EXPECT_FALSE(holding.fire_output);

  const auto expired = run(reference, 151U);
  EXPECT_EQ(expired.mode, V3_CONTROL_AUTO_HOLD);
  EXPECT_NE(expired.status_flags & V3_STATUS_WATCHDOG_HOLD, 0U);
  EXPECT_EQ(expired.status_flags & V3_STATUS_TARGET_ACTIVE, 0U);
  EXPECT_FALSE(expired.fire_output);
}

TEST_F(V3AimControlTest, FirstTargetLossLatchesMeasuredAnglesNotZeroSentinel)
{
  auto reference = valid_reference();
  ASSERT_EQ(run(reference).mode, V3_CONTROL_AUTO_TRACK);

  attitude_.yaw_rad = 0.42F;
  attitude_.pitch_down_rad = -0.17F;
  reference.target_valid = false;
  const auto first_hold = run(reference);
  EXPECT_EQ(first_hold.mode, V3_CONTROL_AUTO_HOLD);
  EXPECT_NEAR(first_hold.yaw_angle_set_rad, 0.42F, 1.0e-6F);
  EXPECT_NEAR(first_hold.pitch_angle_set_rad, -0.17F, 1.0e-6F);

  attitude_.yaw_rad = 0.75F;
  attitude_.pitch_down_rad = 0.31F;
  const auto latched_hold = run(reference);
  EXPECT_NEAR(latched_hold.yaw_angle_set_rad, 0.42F, 1.0e-6F);
  EXPECT_NEAR(latched_hold.pitch_angle_set_rad, -0.17F, 1.0e-6F);
}

TEST_F(V3AimControlTest, SameModeHoldReasonChangesRelatchMeasuredAttitude)
{
  auto reference = valid_reference();
  attitude_.yaw_rad = 0.2F;
  attitude_.pitch_down_rad = -0.1F;
  const auto watchdog_hold = run(reference, 60U);
  ASSERT_EQ(watchdog_hold.mode, V3_CONTROL_AUTO_HOLD);
  ASSERT_NEAR(watchdog_hold.yaw_angle_set_rad, 0.2F, 1.0e-6F);

  attitude_.yaw_rad = 0.6F;
  attitude_.pitch_down_rad = 0.3F;
  reference.target_valid = false;
  const auto no_target_hold = run(reference, 10U);
  EXPECT_EQ(no_target_hold.mode, V3_CONTROL_AUTO_HOLD);
  EXPECT_NEAR(no_target_hold.yaw_angle_set_rad, 0.6F, 1.0e-6F);
  EXPECT_NEAR(no_target_hold.pitch_angle_set_rad, 0.3F, 1.0e-6F);

  attitude_.yaw_rad = -0.4F;
  attitude_.pitch_down_rad = -0.2F;
  reference.target_valid = true;
  reference.reference_time_ec_us = kNowUs - 51'000U;
  const auto reference_time_hold = run(reference, 10U);
  EXPECT_EQ(reference_time_hold.mode, V3_CONTROL_AUTO_HOLD);
  EXPECT_NEAR(reference_time_hold.yaw_angle_set_rad, -0.4F, 1.0e-6F);
  EXPECT_NEAR(reference_time_hold.pitch_angle_set_rad, -0.2F, 1.0e-6F);
}

TEST_F(V3AimControlTest, PositiveYawErrorProducesPositiveRateAndCurrent)
{
  auto reference = valid_reference();
  reference.yaw_ref_rad = 5.0F * kDeg;
  const auto output = run(reference);

  EXPECT_GT(output.yaw_rate_request_rad_s, 0.0F);
  EXPECT_GT(output.yaw_current_request_normalized, 0.0F);
  EXPECT_GT(output.telemetry.yaw_position_error_urad, 0);
}

TEST_F(V3AimControlTest, ZeroErrorAndFeedforwardProduceZeroOutputs)
{
  const auto output = run(valid_reference());

  EXPECT_NEAR(output.yaw_rate_request_rad_s, 0.0F, 1.0e-7F);
  EXPECT_NEAR(output.yaw_current_request_normalized, 0.0F, 1.0e-7F);
  EXPECT_NEAR(output.pitch_velocity_request_rad_s, 0.0F, 1.0e-7F);
  EXPECT_NEAR(output.pitch_torque_request_normalized, 0.0F, 1.0e-7F);
}

TEST_F(V3AimControlTest, DefaultPitchGravityGainAddsNoConstantTorque)
{
  ASSERT_FLOAT_EQ(config_.pitch_gravity_k, 0.0F);
  limits_.pitch_motor_rad = 0.8F;
  const auto output = run(valid_reference());

  EXPECT_NEAR(output.pitch_torque_request_normalized, 0.0F, 1.0e-7F);
}

TEST_F(V3AimControlTest, YawWrapUsesPositiveTwoDegreeShortestPath)
{
  attitude_.yaw_rad = 179.0F * kDeg;
  auto reference = valid_reference();
  reference.yaw_ref_rad = -179.0F * kDeg;
  const auto output = run(reference);

  EXPECT_NEAR(output.yaw_position_error_rad, 2.0F * kDeg, 1.0e-5F);
  EXPECT_GT(output.yaw_rate_request_rad_s, 0.0F);
}

TEST_F(V3AimControlTest, SaturationClampsOutputSetsFlagAndPreventsWindup)
{
  config_.yaw.position_kp = 20.0F;
  config_.yaw.rate_kp = 20.0F;
  config_.yaw.rate_ki = 10.0F;
  config_.yaw.rate_limit_rad_s = 0.2F;
  config_.yaw.output_limit_normalized = 0.3F;
  auto reference = valid_reference();
  reference.yaw_ref_rad = 1.0F;

  const auto first = run(reference);
  EXPECT_FLOAT_EQ(first.yaw_rate_request_rad_s, 0.2F);
  EXPECT_FLOAT_EQ(first.yaw_current_request_normalized, 0.3F);
  EXPECT_NE(first.status_flags & V3_STATUS_YAW_SATURATED, 0U);
  EXPECT_EQ(first.telemetry.yaw_saturation_count, 1U);
  EXPECT_NEAR(first.yaw_pid.i, 0.0F, 1.0e-7F);

  const auto repeated = run(reference);
  EXPECT_NEAR(repeated.yaw_pid.i, 0.0F, 1.0e-7F);
}

TEST_F(V3AimControlTest, ClampsReferenceToConfiguredAxisSafetyBounds)
{
  config_.yaw.reference_angle_limit_rad = 0.2F;
  config_.yaw.reference_rate_limit_rad_s = 0.3F;
  config_.yaw.reference_acceleration_limit_rad_s2 = 0.4F;
  config_.yaw.position_kp = 0.0F;
  config_.yaw.rate_kp = 0.0F;
  config_.yaw.acceleration_kff = 1.0F;
  auto reference = valid_reference();
  reference.yaw_ref_rad = 0.5F;
  reference.yaw_rate_ref_rad_s = 0.6F;
  reference.yaw_acc_ref_rad_s2 = 0.7F;

  const auto output = run(reference);
  EXPECT_FLOAT_EQ(output.yaw_angle_set_rad, 0.2F);
  EXPECT_FLOAT_EQ(output.yaw_rate_feedforward_rad_s, 0.3F);
  EXPECT_FLOAT_EQ(output.yaw_pid.feedforward, 0.4F);
  EXPECT_NE(output.status_flags & V3_STATUS_YAW_SATURATED, 0U);
  EXPECT_NE(
    output.fault_flags & V3_CONTROL_FAULT_REFERENCE_CLAMPED, 0U);
  EXPECT_FALSE(output.fire_output);
}

TEST_F(V3AimControlTest, ModeEpochAndWatchdogTransitionsResetIntegrators)
{
  config_.yaw.position_kp = 1.0F;
  config_.yaw.rate_kp = 0.0F;
  config_.yaw.rate_ki = 1.0F;
  config_.yaw.output_limit_normalized = 1.0F;
  auto reference = valid_reference();
  reference.yaw_ref_rad = 0.2F;

  EXPECT_GT(run(reference).yaw_pid.i, 0.0F);
  EXPECT_GT(run(reference).yaw_pid.i, 0.0F);

  reference.target_valid = false;
  EXPECT_NEAR(run(reference).yaw_pid.i, 0.0F, 1.0e-7F);

  reference = valid_reference();
  reference.yaw_ref_rad = 0.2F;
  EXPECT_GT(run(reference).yaw_pid.i, 0.0F);
  reference.pose_epoch++;
  EXPECT_NEAR(run(reference).yaw_pid.i, 0.0F, 1.0e-7F);

  reference = valid_reference();
  reference.yaw_ref_rad = 0.2F;
  EXPECT_GT(run(reference).yaw_pid.i, 0.0F);
  EXPECT_NEAR(run(reference, 60U).yaw_pid.i, 0.0F, 1.0e-7F);
}

TEST_F(V3AimControlTest, DerivativeUsesMeasuredDt)
{
  config_.yaw.position_kp = 0.0F;
  config_.yaw.rate_kp = 0.0F;
  config_.yaw.rate_ki = 0.0F;
  config_.yaw.rate_kd = 1.0F;
  config_.yaw.rate_limit_rad_s = 10.0F;
  config_.yaw.output_limit_normalized = 1.0F;
  auto reference = valid_reference();
  reference.time_sync_valid = false;
  reference.yaw_rate_ref_rad_s = 0.0F;
  ASSERT_NEAR(run(reference, 10U, 0.01F).yaw_pid.d, 0.0F, 1.0e-7F);

  reference.yaw_rate_ref_rad_s = 0.001F;
  const auto slow = run(reference, 10U, 0.01F, kNowUs + 10'000U);
  EXPECT_NEAR(slow.yaw_pid.d, 0.1F, 1.0e-5F);

  v3_aim_control_init(&controller_);
  reference.yaw_rate_ref_rad_s = 0.0F;
  ASSERT_NEAR(run(reference, 10U, 0.002F).yaw_pid.d, 0.0F, 1.0e-7F);
  reference.yaw_rate_ref_rad_s = 0.001F;
  const auto fast = run(reference, 10U, 0.002F, kNowUs + 2'000U);
  EXPECT_NEAR(fast.yaw_pid.d, 0.5F, 1.0e-5F);
}

TEST_F(V3AimControlTest, RejectsTinyNonfiniteAndOutOfRangeMeasuredDt)
{
  const float bad_dt_values[] = {
    0.0F,
    1.0e-8F,
    config_.maximum_dt_s + 0.001F,
    std::numeric_limits<float>::quiet_NaN(),
    std::numeric_limits<float>::infinity()};

  for (const float bad_dt : bad_dt_values) {
    SCOPED_TRACE(bad_dt);
    v3_aim_control_init(&controller_);
    expect_numeric_fault(run(valid_reference(), 10U, bad_dt));
    EXPECT_FLOAT_EQ(controller_.yaw.integrator, 0.0F);
    EXPECT_FALSE(controller_.yaw.derivative_initialized);
  }
}

TEST_F(V3AimControlTest, RejectsNonfiniteAttitudeConfigLimitsAndIntermediate)
{
  attitude_.yaw_rad = std::numeric_limits<float>::quiet_NaN();
  expect_numeric_fault(run(valid_reference()));

  attitude_.yaw_rad = 0.0F;
  config_.yaw.rate_kp = std::numeric_limits<float>::infinity();
  expect_numeric_fault(run(valid_reference()));

  config_ = v3_aim_control_default_config();
  limits_.pitch_motor_rad = std::numeric_limits<float>::infinity();
  expect_numeric_fault(run(valid_reference()));

  limits_.pitch_motor_rad = 0.0F;
  config_.yaw.output_limit_normalized = 1.5F;
  expect_numeric_fault(run(valid_reference()));

  config_ = v3_aim_control_default_config();
  config_.yaw.rate_kp = std::numeric_limits<float>::max();
  auto reference = valid_reference();
  reference.yaw_ref_rad = 1.0F;
  expect_numeric_fault(run(reference));
}

TEST_F(V3AimControlTest, NumericFaultResetsPoisonedPidAndRecoversCleanly)
{
  config_.yaw.position_kp = 1.0F;
  config_.yaw.rate_kp = 0.0F;
  config_.yaw.rate_ki = 1.0F;
  config_.yaw.rate_kd = 1.0F;
  auto reference = valid_reference();
  reference.yaw_ref_rad = 0.2F;
  ASSERT_GT(run(reference).yaw_pid.i, 0.0F);

  reference.yaw_ref_rad = std::numeric_limits<float>::quiet_NaN();
  expect_numeric_fault(run(reference));
  EXPECT_FLOAT_EQ(controller_.yaw.integrator, 0.0F);
  EXPECT_FALSE(controller_.yaw.derivative_initialized);

  reference.yaw_ref_rad = attitude_.yaw_rad;
  const auto recovered = run(reference);
  EXPECT_EQ(recovered.mode, V3_CONTROL_AUTO_TRACK);
  EXPECT_NEAR(recovered.yaw_current_request_normalized, 0.0F, 1.0e-7F);
  EXPECT_NEAR(recovered.yaw_pid.d, 0.0F, 1.0e-7F);
}

TEST_F(V3AimControlTest, NullRequiredInputResetsStateBeforeValidRecovery)
{
  enum class MissingInput {
    Reference,
    Attitude,
    Limits,
    Config
  };
  const MissingInput missing_inputs[] = {
    MissingInput::Reference,
    MissingInput::Attitude,
    MissingInput::Limits,
    MissingInput::Config};

  for (const auto missing : missing_inputs) {
    SCOPED_TRACE(static_cast<int>(missing));
    config_ = v3_aim_control_default_config();
    config_.yaw.position_kp = 1.0F;
    config_.yaw.rate_kp = 0.0F;
    config_.yaw.rate_ki = 1.0F;
    config_.yaw.rate_kd = 1.0F;
    v3_aim_control_init(&controller_);
    auto reference = valid_reference();
    reference.yaw_ref_rad = 0.2F;
    ASSERT_GT(run(reference).yaw_pid.i, 0.0F);
    ASSERT_TRUE(controller_.yaw.derivative_initialized);

    const auto fault = v3_aim_control_step(
      &controller_,
      missing == MissingInput::Reference ? nullptr : &reference,
      missing == MissingInput::Attitude ? nullptr : &attitude_,
      missing == MissingInput::Limits ? nullptr : &limits_,
      kNowUs,
      0.002F,
      missing == MissingInput::Config ? nullptr : &config_);
    expect_numeric_fault(fault);
    EXPECT_TRUE(controller_.initialized);
    EXPECT_EQ(controller_.previous_mode, V3_CONTROL_FAULT);
    EXPECT_FLOAT_EQ(controller_.yaw.integrator, 0.0F);
    EXPECT_FLOAT_EQ(controller_.pitch.integrator, 0.0F);
    EXPECT_FALSE(controller_.yaw.derivative_initialized);
    EXPECT_FALSE(controller_.pitch.derivative_initialized);
    EXPECT_FALSE(controller_.hold_latched);

    reference.yaw_ref_rad = attitude_.yaw_rad;
    const auto recovered = run(reference);
    EXPECT_EQ(recovered.mode, V3_CONTROL_AUTO_TRACK);
    EXPECT_NEAR(recovered.yaw_current_request_normalized, 0.0F, 1.0e-7F);
    EXPECT_NEAR(recovered.yaw_pid.i, 0.0F, 1.0e-7F);
    EXPECT_NEAR(recovered.yaw_pid.d, 0.0F, 1.0e-7F);
  }
}

TEST_F(V3AimControlTest, SynchronizedReferenceExtrapolatesAngleRateAndAcceleration)
{
  config_.yaw.position_kp = 1.0F;
  config_.yaw.rate_kp = 1.0F;
  config_.yaw.acceleration_kff = 0.1F;
  auto reference = valid_reference();
  reference.reference_time_ec_us = kNowUs - 20'000U;
  reference.yaw_ref_rad = 0.1F;
  reference.yaw_rate_ref_rad_s = 0.2F;
  reference.yaw_acc_ref_rad_s2 = 1.0F;

  const auto output = run(reference);
  EXPECT_NEAR(output.yaw_angle_set_rad, 0.1042F, 1.0e-6F);
  EXPECT_NEAR(output.yaw_rate_feedforward_rad_s, 0.22F, 1.0e-6F);
  EXPECT_NEAR(output.yaw_pid.feedforward, 0.1F, 1.0e-6F);
}

TEST_F(V3AimControlTest, AngleOnlyYawUsesShortestPathAcrossPlusMinus180)
{
  config_.yaw.position_kp = 1.0F;
  config_.yaw.rate_kp = 0.0F;
  config_.yaw.rate_ki = 0.0F;
  config_.yaw.rate_kd = 0.0F;
  const struct {
    float actual_deg;
    float reference_deg;
    float expected_error_deg;
  } cases[] = {
    {179.0F, -179.0F, 2.0F},
    {-179.0F, 179.0F, -2.0F},
  };
  for (const auto &sample : cases) {
    SCOPED_TRACE(sample.actual_deg);
    v3_aim_control_init(&controller_);
    attitude_.yaw_rad = sample.actual_deg * kDeg;
    auto reference = valid_reference();
    reference.fire_request = false;
    reference.velocity_valid = false;
    reference.acceleration_valid = false;
    reference.yaw_ref_rad = sample.reference_deg * kDeg;
    const auto output = run(reference);
    ASSERT_EQ(output.mode, V3_CONTROL_AUTO_TRACK);
    EXPECT_FALSE(output.fire_output);
    EXPECT_NEAR(output.yaw_position_error_rad,
                sample.expected_error_deg * kDeg, 1.0e-5F);
    EXPECT_NEAR(output.yaw_rate_request_rad_s,
                sample.expected_error_deg * kDeg, 1.0e-5F);
  }
}

TEST_F(V3AimControlTest, ReferenceTimestampFaultIsIndependentOfReceiveAge)
{
  auto reference = valid_reference();
  reference.reference_time_ec_us = kNowUs - 51'000U;
  const auto output = run(reference, 10U);

  EXPECT_NE(output.status_flags & V3_STATUS_REFERENCE_TIME_FAULT, 0U);
  EXPECT_EQ(output.status_flags & V3_STATUS_WATCHDOG_HOLD, 0U);
  EXPECT_EQ(controller_.previous_watchdog_state, 0U);
  EXPECT_EQ(output.mode, V3_CONTROL_AUTO_HOLD);
  EXPECT_FALSE(output.fire_output);
}

TEST_F(V3AimControlTest, UnsynchronizedReferenceSkipsExtrapolationAndDisablesFire)
{
  auto reference = valid_reference();
  reference.time_sync_valid = false;
  reference.reference_time_ec_us = kNowUs - 200'000U;
  reference.yaw_ref_rad = 0.1F;
  reference.yaw_rate_ref_rad_s = 0.2F;
  reference.yaw_acc_ref_rad_s2 = 1.0F;

  const auto output = run(reference, 10U);
  EXPECT_EQ(output.mode, V3_CONTROL_AUTO_TRACK);
  EXPECT_NEAR(output.yaw_angle_set_rad, 0.1F, 1.0e-6F);
  EXPECT_NEAR(output.yaw_rate_feedforward_rad_s, 0.2F, 1.0e-6F);
  EXPECT_FALSE(output.fire_output);
}

TEST_F(V3AimControlTest, MechanicalLimitAndInvalidTimingFailSafeFire)
{
  config_.fire_position_tolerance_rad = 1.0F;
  config_.fire_rate_tolerance_rad_s = 1.0F;
  limits_.yaw_limit_active = true;
  auto limited = run(valid_reference());
  EXPECT_NE(limited.status_flags & V3_STATUS_MECHANICAL_LIMIT, 0U);
  EXPECT_FLOAT_EQ(limited.yaw_current_request_normalized, 0.0F);
  EXPECT_FALSE(limited.fire_output);

  limits_.yaw_limit_active = false;
  const auto bad_dt = run(valid_reference(), 10U, 0.0F);
  EXPECT_NE(bad_dt.status_flags & V3_STATUS_LOOP_TIMING_FAULT, 0U);
  EXPECT_EQ(bad_dt.mode, V3_CONTROL_FAULT);
  EXPECT_FALSE(bad_dt.fire_output);
}

TEST_F(V3AimControlTest, MechanicalLimitResetsAxisPidAndHasNoReleaseKick)
{
  config_.yaw.position_kp = 1.0F;
  config_.yaw.rate_kp = 0.0F;
  config_.yaw.rate_ki = 1.0F;
  auto reference = valid_reference();
  reference.yaw_ref_rad = 0.2F;
  ASSERT_GT(run(reference).yaw_pid.i, 0.0F);

  limits_.yaw_limit_active = true;
  const auto limited = run(reference);
  EXPECT_EQ(limited.mode, V3_CONTROL_AUTO_HOLD);
  EXPECT_FLOAT_EQ(limited.yaw_current_request_normalized, 0.0F);
  EXPECT_FLOAT_EQ(controller_.yaw.integrator, 0.0F);
  EXPECT_FALSE(controller_.yaw.derivative_initialized);

  limits_.yaw_limit_active = false;
  reference.yaw_ref_rad = attitude_.yaw_rad;
  const auto released = run(reference);
  EXPECT_NEAR(released.yaw_current_request_normalized, 0.0F, 1.0e-7F);
  EXPECT_NEAR(released.yaw_pid.i, 0.0F, 1.0e-7F);
}

TEST_F(V3AimControlTest, EveryMechanicalLimitSetTransitionRelatchesHold)
{
  struct Transition {
    bool from_yaw;
    bool from_pitch;
    bool to_yaw;
    bool to_pitch;
    const char *name;
  };
  const Transition transitions[] = {
    {true, false, false, true, "yaw-to-pitch"},
    {false, true, true, false, "pitch-to-yaw"},
    {true, false, true, true, "yaw-to-both"},
    {false, true, true, true, "pitch-to-both"}};

  for (const auto &transition : transitions) {
    SCOPED_TRACE(transition.name);
    v3_aim_control_init(&controller_);
    limits_.yaw_limit_active = transition.from_yaw;
    limits_.pitch_limit_active = transition.from_pitch;
    attitude_.yaw_rad = 0.1F;
    attitude_.pitch_down_rad = -0.2F;
    ASSERT_EQ(run(valid_reference()).mode, V3_CONTROL_AUTO_HOLD);

    attitude_.yaw_rad = 0.7F;
    attitude_.pitch_down_rad = 0.4F;
    limits_.yaw_limit_active = transition.to_yaw;
    limits_.pitch_limit_active = transition.to_pitch;
    const auto changed = run(valid_reference());

    EXPECT_EQ(changed.mode, V3_CONTROL_AUTO_HOLD);
    EXPECT_NEAR(changed.yaw_angle_set_rad, 0.7F, 1.0e-6F);
    EXPECT_NEAR(changed.pitch_angle_set_rad, 0.4F, 1.0e-6F);
    EXPECT_NEAR(changed.yaw_current_request_normalized, 0.0F, 1.0e-7F);
    EXPECT_NEAR(changed.pitch_torque_request_normalized, 0.0F, 1.0e-7F);
  }
}

TEST_F(V3AimControlTest, EveryMechanicalLimitSetReleaseHasNoPidKick)
{
  struct LimitSet {
    bool yaw;
    bool pitch;
    const char *name;
  };
  const LimitSet limit_sets[] = {
    {true, false, "yaw"},
    {false, true, "pitch"},
    {true, true, "both"}};

  for (const auto &limit_set : limit_sets) {
    SCOPED_TRACE(limit_set.name);
    config_ = v3_aim_control_default_config();
    config_.yaw.position_kp = 1.0F;
    config_.yaw.rate_kp = 0.0F;
    config_.yaw.rate_ki = 1.0F;
    config_.yaw.rate_kd = 1.0F;
    config_.pitch.position_kp = 1.0F;
    config_.pitch.rate_kp = 0.0F;
    config_.pitch.rate_ki = 1.0F;
    config_.pitch.rate_kd = 1.0F;
    v3_aim_control_init(&controller_);
    auto reference = valid_reference();
    reference.yaw_ref_rad = 0.2F;
    reference.pitch_ref_rad = -0.2F;
    ASSERT_EQ(run(reference).mode, V3_CONTROL_AUTO_TRACK);

    limits_.yaw_limit_active = limit_set.yaw;
    limits_.pitch_limit_active = limit_set.pitch;
    ASSERT_EQ(run(reference).mode, V3_CONTROL_AUTO_HOLD);

    limits_.yaw_limit_active = false;
    limits_.pitch_limit_active = false;
    reference.yaw_ref_rad = attitude_.yaw_rad;
    reference.pitch_ref_rad = attitude_.pitch_down_rad;
    const auto released = run(reference);
    EXPECT_EQ(released.mode, V3_CONTROL_AUTO_TRACK);
    EXPECT_NEAR(released.yaw_current_request_normalized, 0.0F, 1.0e-7F);
    EXPECT_NEAR(released.pitch_torque_request_normalized, 0.0F, 1.0e-7F);
    EXPECT_NEAR(released.yaw_pid.i, 0.0F, 1.0e-7F);
    EXPECT_NEAR(released.pitch_pid.i, 0.0F, 1.0e-7F);
    EXPECT_NEAR(released.yaw_pid.d, 0.0F, 1.0e-7F);
    EXPECT_NEAR(released.pitch_pid.d, 0.0F, 1.0e-7F);
  }
}

TEST_F(V3AimControlTest, FireOutputRequiresEverySafetyGate)
{
  config_.fire_position_tolerance_rad = 0.02F;
  config_.fire_rate_tolerance_rad_s = 0.2F;
  auto reference = valid_reference();

  const auto safe = run(reference);
  EXPECT_TRUE(safe.fire_output);
  EXPECT_NE(safe.status_flags & V3_STATUS_FIRE_OUTPUT, 0U);

  limits_.safety_fire_permitted = false;
  const auto externally_blocked = run(reference);
  EXPECT_FALSE(externally_blocked.fire_output);
  EXPECT_EQ(externally_blocked.status_flags & V3_STATUS_FIRE_OUTPUT, 0U);
}

TEST_F(V3AimControlTest, ConvertsCoherentMailboxSnapshotIntoSiReference)
{
  v3_command_snapshot_t snapshot{};
  snapshot.reference.pose_epoch = 7U;
  snapshot.reference.flags =
    V3_REFERENCE_CONTROL_ENABLE |
    V3_REFERENCE_TARGET_VALID |
    V3_REFERENCE_FIRE_REQUEST |
    V3_REFERENCE_VELOCITY_VALID |
    V3_REFERENCE_ACCELERATION_VALID |
    V3_REFERENCE_TIME_SYNC_VALID;
  snapshot.reference.reference_time_ec_us = 1234U;
  snapshot.reference.yaw_ref_urad = 500'000;
  snapshot.reference.pitch_ref_urad = -250'000;
  snapshot.reference.yaw_vel_ref_urad_s = 30'000;
  snapshot.reference.pitch_vel_ref_urad_s = -40'000;
  snapshot.reference.yaw_acc_ref_urad_s2 = 50'000;
  snapshot.reference.pitch_acc_ref_urad_s2 = -60'000;
  snapshot.sequence = 99U;
  snapshot.received_at_us = 5678U;

  const auto reference =
    v3_reference_input_from_mailbox(&snapshot, true);
  EXPECT_TRUE(reference.available);
  EXPECT_TRUE(reference.control_enable);
  EXPECT_TRUE(reference.target_valid);
  EXPECT_TRUE(reference.fire_request);
  EXPECT_TRUE(reference.velocity_valid);
  EXPECT_TRUE(reference.acceleration_valid);
  EXPECT_TRUE(reference.time_sync_valid);
  EXPECT_EQ(reference.pose_epoch, 7U);
  EXPECT_EQ(reference.sequence, 99U);
  EXPECT_EQ(reference.reference_time_ec_us, 1234U);
  EXPECT_EQ(reference.received_at_us, 5678U);
  EXPECT_FLOAT_EQ(reference.yaw_ref_rad, 0.5F);
  EXPECT_FLOAT_EQ(reference.pitch_ref_rad, -0.25F);
  EXPECT_FLOAT_EQ(reference.yaw_rate_ref_rad_s, 0.03F);
  EXPECT_FLOAT_EQ(reference.pitch_rate_ref_rad_s, -0.04F);
  EXPECT_FLOAT_EQ(reference.yaw_acc_ref_rad_s2, 0.05F);
  EXPECT_FLOAT_EQ(reference.pitch_acc_ref_rad_s2, -0.06F);
}

TEST_F(V3AimControlTest, ProducesExactWireTelemetryAndPidTerms)
{
  config_.yaw.position_kp = 1.0F;
  config_.yaw.rate_kp = 2.0F;
  config_.yaw.rate_ki = 0.5F;
  config_.yaw.rate_kd = 0.0F;
  limits_.yaw_encoder = 4321U;
  limits_.pitch_motor_rad = 0.25F;
  limits_.rx_crc_error_count = 8U;
  limits_.rx_drop_count = 9U;
  auto reference = valid_reference();
  reference.yaw_ref_rad = 0.01F;

  const auto output = run(reference);
  EXPECT_EQ(output.telemetry.yaw_position_error_urad, 10'000);
  EXPECT_EQ(output.telemetry.yaw_rate_reference_urad_s, 10'000);
  EXPECT_EQ(output.telemetry.yaw_rate_error_urad_s, 10'000);
  EXPECT_EQ(output.telemetry.yaw_encoder, 4321U);
  EXPECT_EQ(output.telemetry.pitch_motor_mdeg, 14'324);
  EXPECT_EQ(output.telemetry.control_loop_dt_us, 2000U);
  EXPECT_EQ(output.telemetry.control_loop_dt_max_us, 2000U);
  EXPECT_EQ(output.telemetry.rx_crc_error_count, 8U);
  EXPECT_EQ(output.telemetry.rx_drop_count, 9U);
  EXPECT_GT(output.yaw_pid.p, 0.0F);
  EXPECT_GT(output.yaw_pid.i, 0.0F);
}

TEST_F(V3AimControlTest, TakesAndResetsTelemetryDtMaximumWindow)
{
  auto reference = valid_reference();
  EXPECT_EQ(
    run(reference, 10U, 0.002F).telemetry.control_loop_dt_max_us,
    2000U);
  EXPECT_EQ(
    run(reference, 10U, 0.004F, kNowUs + 4'000U)
      .telemetry.control_loop_dt_max_us,
    4000U);

  EXPECT_EQ(v3_aim_control_take_dt_max_us(&controller_), 4000U);
  EXPECT_EQ(v3_aim_control_take_dt_max_us(&controller_), 0U);
  EXPECT_EQ(v3_aim_control_take_dt_max_us(nullptr), 0U);
  EXPECT_EQ(
    run(reference, 10U, 0.003F, kNowUs + 7'000U)
      .telemetry.control_loop_dt_max_us,
    3000U);
}

TEST(V3AimControlConversions, KeepMotorUnitsAtNamedIntegrationBoundaries)
{
  EXPECT_FLOAT_EQ(v3_yaw_axis_rate_to_motor_rpm(2.0F, 3.0F), 180.0F / kPi);
  EXPECT_FLOAT_EQ(v3_yaw_normalized_to_motor_current(0.25F, 12.0F), 3.0F);
  EXPECT_FLOAT_EQ(v3_pitch_axis_rate_to_dm_velocity(-2.0F, 4.0F), -8.0F);
  EXPECT_FLOAT_EQ(v3_pitch_normalized_to_dm_torque(-0.5F, 6.0F), -3.0F);
}

}  // namespace
