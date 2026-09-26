#include "V3AimWorld.h"
#include "V3McuTime.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

namespace {

constexpr float kPi = 3.14159265358979323846F;

v3_quaternion_t axis_angle(float x, float y, float z, float angle)
{
  const float half = angle * 0.5F;
  const float sine = std::sin(half);
  return {std::cos(half), x * sine, y * sine, z * sine};
}

v3_quaternion_t yaw_q(float angle)
{
  return axis_angle(0.0F, 0.0F, 1.0F, angle);
}

v3_quaternion_t pitch_q(float angle)
{
  return axis_angle(0.0F, 1.0F, 0.0F, angle);
}

v3_quaternion_t conjugate(v3_quaternion_t q)
{
  return {q.w, -q.x, -q.y, -q.z};
}

v3_quaternion_t multiply(v3_quaternion_t lhs, v3_quaternion_t rhs)
{
  return {
    lhs.w * rhs.w - lhs.x * rhs.x - lhs.y * rhs.y - lhs.z * rhs.z,
    lhs.w * rhs.x + lhs.x * rhs.w + lhs.y * rhs.z - lhs.z * rhs.y,
    lhs.w * rhs.y - lhs.x * rhs.z + lhs.y * rhs.w + lhs.z * rhs.x,
    lhs.w * rhs.z + lhs.x * rhs.y - lhs.y * rhs.x + lhs.z * rhs.w};
}

v3_quaternion_t zyx_q(float yaw, float pitch, float roll)
{
  return multiply(
    multiply(yaw_q(yaw), pitch_q(pitch)),
    axis_angle(1.0F, 0.0F, 0.0F, roll));
}

constexpr v3_quaternion_t kIdentity{1.0F, 0.0F, 0.0F, 0.0F};
constexpr v3_vector3_t kZeroGyro{0.0F, 0.0F, 0.0F};

}  // namespace

TEST(V3AimWorld, PublishesIdentityAndYawFromGunForwardVector)
{
  v3_aim_world_t world{};
  v3_aim_world_init(&world, kIdentity, kIdentity, 10U);

  EXPECT_FALSE(v3_aim_world_snapshot(&world).valid);
  ASSERT_TRUE(v3_aim_world_update(&world, kIdentity, kZeroGyro, 1000U));
  auto snapshot = v3_aim_world_snapshot(&world);
  EXPECT_TRUE(snapshot.valid);
  EXPECT_FALSE(snapshot.stale_sample);
  EXPECT_NEAR(snapshot.yaw_rad, 0.0F, 1.0e-6F);
  EXPECT_NEAR(snapshot.pitch_down_rad, 0.0F, 1.0e-6F);

  ASSERT_TRUE(v3_aim_world_update(&world, yaw_q(0.5F), kZeroGyro, 2000U));
  snapshot = v3_aim_world_snapshot(&world);
  EXPECT_NEAR(snapshot.yaw_rad, 0.5F, 1.0e-5F);
  EXPECT_NEAR(snapshot.pitch_down_rad, 0.0F, 1.0e-5F);
  EXPECT_EQ(snapshot.sample_time_us, 2000U);
}

TEST(V3AimWorld, UsesDownPositivePitchFromGunForwardVector)
{
  v3_aim_world_t world{};
  v3_aim_world_init(&world, kIdentity, kIdentity, 3U);

  ASSERT_TRUE(v3_aim_world_update(&world, pitch_q(0.2F), kZeroGyro, 20U));
  const auto snapshot = v3_aim_world_snapshot(&world);
  EXPECT_NEAR(snapshot.yaw_rad, 0.0F, 1.0e-5F);
  EXPECT_NEAR(snapshot.pitch_down_rad, 0.2F, 1.0e-5F);
}

TEST(V3AimWorld, TiltedInitializationAndRezeroPreserveGravityAndHorizontalHeight)
{
  v3_aim_world_t world{};
  ASSERT_TRUE(v3_aim_world_init(&world, zyx_q(0.7F, 0.3F, -0.2F), kIdentity, 9U));
  for (int i = 0; i < 3; ++i) {
    const float heading = 0.7F + i * 0.4F;
    ASSERT_TRUE(v3_aim_world_update(
      &world, zyx_q(heading, 0.3F, -0.2F), kZeroGyro, 1000U + i * 1000U));
    const auto s = v3_aim_world_snapshot(&world);
    EXPECT_NEAR(s.yaw_rad, i * 0.4F, 1e-5F);
    EXPECT_NEAR(s.pitch_down_rad, 0.3F, 1e-5F);
    const auto q = s.q_aim_world_from_gimbal;
    // The world height of a point 2 m in front of the barrel is invariant
    // under a horizontal yaw sweep, even when initialization was tilted.
    EXPECT_NEAR(4.0F * (q.x * q.z - q.w * q.y), -0.5910404F, 1e-5F);
    EXPECT_NEAR(std::atan2(2 * (q.w*q.x + q.y*q.z),
                          1 - 2 * (q.x*q.x + q.y*q.y)), -0.2F, 1e-5F);
  }
  ASSERT_TRUE(v3_aim_world_rezero(&world, zyx_q(1.5F, 0.3F, -0.2F), 4000U));
  const auto s = v3_aim_world_snapshot(&world);
  EXPECT_EQ(s.pose_epoch, 10U);
  EXPECT_NEAR(s.yaw_rad, 0.0F, 1e-5F);
  EXPECT_NEAR(s.pitch_down_rad, 0.3F, 1e-5F);
}

TEST(V3AimWorld, SingularRezeroDoesNotChangeBasisOrEpoch)
{
  v3_aim_world_t world{};
  ASSERT_TRUE(v3_aim_world_init(&world, yaw_q(0.2F), kIdentity, 9U));
  ASSERT_TRUE(v3_aim_world_update(&world, yaw_q(0.4F), kZeroGyro, 1000U));
  EXPECT_FALSE(v3_aim_world_rezero(&world, pitch_q(kPi / 2), 2000U));
  EXPECT_EQ(v3_aim_world_snapshot(&world).pose_epoch, 9U);
  ASSERT_TRUE(v3_aim_world_update(&world, yaw_q(0.4F), kZeroGyro, 3000U));
  EXPECT_NEAR(v3_aim_world_snapshot(&world).yaw_rad, 0.2F, 1e-5F);
}

TEST(V3AimWorld, RezeroRebasesLocallyAndIncrementsEpoch)
{
  v3_aim_world_t world{};
  v3_aim_world_init(&world, kIdentity, kIdentity, 10U);
  ASSERT_TRUE(v3_aim_world_update(&world, yaw_q(0.5F), kZeroGyro, 2000U));

  ASSERT_TRUE(v3_aim_world_rezero(&world, yaw_q(0.5F), 3000U));
  const auto snapshot = v3_aim_world_snapshot(&world);
  EXPECT_TRUE(snapshot.valid);
  EXPECT_EQ(snapshot.pose_epoch, 11U);
  EXPECT_NEAR(snapshot.yaw_rad, 0.0F, 1.0e-5F);
  EXPECT_NEAR(snapshot.pitch_down_rad, 0.0F, 1.0e-5F);
}

TEST(V3AimWorld, AppliesSensorFromGimbalMountingBeforeLocalRebase)
{
  const auto q_sensor_from_gimbal = yaw_q(0.5F * kPi);
  const auto q_earth_from_sensor = conjugate(q_sensor_from_gimbal);
  v3_aim_world_t world{};
  v3_aim_world_init(
    &world, q_earth_from_sensor, q_sensor_from_gimbal, 5U);

  ASSERT_TRUE(v3_aim_world_update(
    &world, q_earth_from_sensor, kZeroGyro, 100U));
  const auto snapshot = v3_aim_world_snapshot(&world);
  EXPECT_NEAR(snapshot.q_aim_world_from_gimbal.w, 1.0F, 1.0e-5F);
  EXPECT_NEAR(snapshot.q_aim_world_from_gimbal.x, 0.0F, 1.0e-5F);
  EXPECT_NEAR(snapshot.q_aim_world_from_gimbal.y, 0.0F, 1.0e-5F);
  EXPECT_NEAR(snapshot.q_aim_world_from_gimbal.z, 0.0F, 1.0e-5F);
  EXPECT_NEAR(snapshot.yaw_rad, 0.0F, 1.0e-5F);
  EXPECT_NEAR(snapshot.pitch_down_rad, 0.0F, 1.0e-5F);
}

TEST(V3AimWorld, ConvertsBodyGyroToZyxYawAndPitchRates)
{
  v3_aim_world_t world{};
  v3_aim_world_init(&world, kIdentity, kIdentity, 7U);
  const v3_vector3_t body_gyro{0.1F, 0.2F, 0.3F};

  ASSERT_TRUE(v3_aim_world_update(
    &world, zyx_q(0.4F, 0.2F, 0.3F), body_gyro, 1234U));
  const auto snapshot = v3_aim_world_snapshot(&world);
  EXPECT_TRUE(std::isfinite(snapshot.yaw_rate_rad_s));
  EXPECT_TRUE(std::isfinite(snapshot.pitch_rate_rad_s));
  EXPECT_NEAR(snapshot.yaw_rate_rad_s, 0.352736F, 1.0e-5F);
  EXPECT_NEAR(snapshot.pitch_rate_rad_s, 0.102411F, 1.0e-5F);
}

TEST(V3AimWorld, RejectsExactEulerSingularityWithoutReplacingAttitude)
{
  v3_aim_world_t world{};
  v3_aim_world_init(&world, kIdentity, kIdentity, 14U);
  ASSERT_TRUE(v3_aim_world_update(
    &world, yaw_q(0.25F), {0.0F, 0.0F, 0.3F}, 1000U));
  const auto accepted = v3_aim_world_snapshot(&world);

  EXPECT_FALSE(v3_aim_world_update(
    &world, pitch_q(0.5F * kPi), {0.0F, 0.0F, 1.0F}, 1100U));
  const auto rejected = v3_aim_world_snapshot(&world);
  EXPECT_FALSE(rejected.valid);
  EXPECT_FALSE(rejected.stale_sample);
  EXPECT_EQ(rejected.sample_time_us, accepted.sample_time_us);
  EXPECT_FLOAT_EQ(rejected.yaw_rad, accepted.yaw_rad);
  EXPECT_FLOAT_EQ(rejected.pitch_down_rad, accepted.pitch_down_rad);
  EXPECT_FLOAT_EQ(rejected.yaw_rate_rad_s, accepted.yaw_rate_rad_s);
  EXPECT_FLOAT_EQ(rejected.pitch_rate_rad_s, accepted.pitch_rate_rad_s);
  EXPECT_FLOAT_EQ(
    rejected.q_aim_world_from_gimbal.w,
    accepted.q_aim_world_from_gimbal.w);
  EXPECT_FLOAT_EQ(
    rejected.q_aim_world_from_gimbal.x,
    accepted.q_aim_world_from_gimbal.x);
  EXPECT_FLOAT_EQ(
    rejected.q_aim_world_from_gimbal.y,
    accepted.q_aim_world_from_gimbal.y);
  EXPECT_FLOAT_EQ(
    rejected.q_aim_world_from_gimbal.z,
    accepted.q_aim_world_from_gimbal.z);
}

TEST(V3AimWorld, RejectsNearEulerSingularityWithoutPublishingHugeRate)
{
  v3_aim_world_t world{};
  v3_aim_world_init(&world, kIdentity, kIdentity, 15U);
  ASSERT_TRUE(v3_aim_world_update(
    &world, yaw_q(-0.2F), {0.0F, 0.0F, 0.4F}, 2000U));
  const auto accepted = v3_aim_world_snapshot(&world);

  EXPECT_FALSE(v3_aim_world_update(
    &world, pitch_q(-0.5F * kPi + 0.01F), {0.0F, 0.0F, 1.0F}, 2100U));
  const auto rejected = v3_aim_world_snapshot(&world);
  EXPECT_FALSE(rejected.valid);
  EXPECT_FALSE(rejected.stale_sample);
  EXPECT_EQ(rejected.sample_time_us, accepted.sample_time_us);
  EXPECT_FLOAT_EQ(rejected.yaw_rad, accepted.yaw_rad);
  EXPECT_FLOAT_EQ(rejected.pitch_down_rad, accepted.pitch_down_rad);
  EXPECT_FLOAT_EQ(rejected.yaw_rate_rad_s, accepted.yaw_rate_rad_s);
  EXPECT_FLOAT_EQ(rejected.pitch_rate_rad_s, accepted.pitch_rate_rad_s);
}

TEST(V3AimWorld, RotatesSensorGyroThroughMountingCalibration)
{
  const auto mounting = yaw_q(0.5F * kPi);
  v3_aim_world_t world{};
  v3_aim_world_init(&world, kIdentity, mounting, 8U);
  const v3_vector3_t sensor_gyro{1.0F, 0.0F, 0.0F};

  ASSERT_TRUE(v3_aim_world_update(
    &world, kIdentity, sensor_gyro, 500U));
  const auto snapshot = v3_aim_world_snapshot(&world);
  EXPECT_NEAR(snapshot.yaw_rate_rad_s, 0.0F, 1.0e-5F);
  EXPECT_NEAR(snapshot.pitch_rate_rad_s, -1.0F, 1.0e-5F);
}

TEST(V3AimWorld, NormalizesNearUnitQuaternionAndRejectsBadSamples)
{
  v3_aim_world_t world{};
  v3_aim_world_init(&world, kIdentity, kIdentity, 9U);
  const v3_quaternion_t scaled_yaw{
    1.05F * yaw_q(0.25F).w,
    0.0F,
    0.0F,
    1.05F * yaw_q(0.25F).z};

  ASSERT_TRUE(v3_aim_world_update(
    &world, scaled_yaw, kZeroGyro, 1000U));
  EXPECT_NEAR(v3_aim_world_snapshot(&world).yaw_rad, 0.25F, 1.0e-5F);

  EXPECT_FALSE(v3_aim_world_update(
    &world, {0.8F, 0.0F, 0.0F, 0.0F}, kZeroGyro, 1001U));
  EXPECT_FALSE(v3_aim_world_snapshot(&world).valid);
  EXPECT_FALSE(v3_aim_world_snapshot(&world).stale_sample);

  const float nan = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(v3_aim_world_update(
    &world, {nan, 0.0F, 0.0F, 0.0F}, kZeroGyro, 1002U));
  EXPECT_FALSE(v3_aim_world_update(
    &world, kIdentity, {0.0F, nan, 0.0F}, 1003U));
}

TEST(V3AimWorld, MarksDuplicateOrOlderSampleStaleUntilFreshUpdate)
{
  v3_aim_world_t world{};
  v3_aim_world_init(&world, kIdentity, kIdentity, 12U);
  ASSERT_TRUE(v3_aim_world_update(
    &world, yaw_q(0.1F), kZeroGyro, 2000U));

  EXPECT_FALSE(v3_aim_world_update(
    &world, yaw_q(0.2F), kZeroGyro, 2000U));
  auto snapshot = v3_aim_world_snapshot(&world);
  EXPECT_FALSE(snapshot.valid);
  EXPECT_TRUE(snapshot.stale_sample);
  EXPECT_EQ(snapshot.sample_time_us, 2000U);
  EXPECT_NEAR(snapshot.yaw_rad, 0.1F, 1.0e-5F);

  EXPECT_FALSE(v3_aim_world_update(
    &world, yaw_q(0.2F), kZeroGyro, 1999U));
  EXPECT_TRUE(v3_aim_world_snapshot(&world).stale_sample);

  ASSERT_TRUE(v3_aim_world_update(
    &world, yaw_q(0.2F), kZeroGyro, 2001U));
  snapshot = v3_aim_world_snapshot(&world);
  EXPECT_TRUE(snapshot.valid);
  EXPECT_FALSE(snapshot.stale_sample);
  EXPECT_NEAR(snapshot.yaw_rad, 0.2F, 1.0e-5F);
}

TEST(V3AimWorld, AcceptsMcuTimestampWrapAsFresh)
{
  v3_aim_world_t world{};
  v3_aim_world_init(&world, kIdentity, kIdentity, 13U);
  ASSERT_TRUE(v3_aim_world_update(
    &world, kIdentity, kZeroGyro, UINT32_MAX - 2U));

  ASSERT_TRUE(v3_aim_world_update(
    &world, yaw_q(0.1F), kZeroGyro, 1U));
  EXPECT_TRUE(v3_aim_world_snapshot(&world).valid);
  EXPECT_EQ(v3_aim_world_snapshot(&world).sample_time_us, 1U);
}

TEST(V3McuTime, ResolvesDistinctSubMillisecondSamplesAndPendingTick)
{
  constexpr std::uint32_t reload = 167999U;
  std::uint32_t first = 0U;
  std::uint32_t second = 0U;
  std::uint32_t pending = 0U;

  ASSERT_TRUE(v3_mcu_time_from_systick(
    42U, reload, 151199U, false, &first));
  ASSERT_TRUE(v3_mcu_time_from_systick(
    42U, reload, 134399U, false, &second));
  ASSERT_TRUE(v3_mcu_time_from_systick(
    42U, reload, 125999U, true, &pending));

  EXPECT_EQ(first, 42100U);
  EXPECT_EQ(second, 42200U);
  EXPECT_EQ(pending, 43250U);
  EXPECT_LT(first, second);
}

TEST(V3McuTime, RemainsMonotonicAcrossZeroReloadAndHandledTick)
{
  constexpr std::uint32_t reload = 167999U;
  std::uint32_t before_zero = 0U;
  std::uint32_t at_zero_pending = 0U;
  std::uint32_t after_reload_pending = 0U;
  std::uint32_t after_tick_handled = 0U;

  ASSERT_TRUE(v3_mcu_time_from_systick(
    42U, reload, 1U, false, &before_zero));
  ASSERT_TRUE(v3_mcu_time_from_systick(
    42U, reload, 0U, true, &at_zero_pending));
  ASSERT_TRUE(v3_mcu_time_from_systick(
    42U, reload, reload, true, &after_reload_pending));
  ASSERT_TRUE(v3_mcu_time_from_systick(
    43U, reload, 167831U, false, &after_tick_handled));

  EXPECT_EQ(before_zero, 42999U);
  EXPECT_EQ(at_zero_pending, 43000U);
  EXPECT_EQ(after_reload_pending, 43000U);
  EXPECT_EQ(after_tick_handled, 43001U);
  EXPECT_LE(at_zero_pending - before_zero, 1U);
  EXPECT_LE(after_reload_pending - at_zero_pending, 1U);
  EXPECT_LE(after_tick_handled - after_reload_pending, 1U);
}

TEST(V3McuTime, RetriesWhenPendingChangesAroundCounterRead)
{
  EXPECT_FALSE(v3_mcu_time_sample_needs_retry(false, false));
  EXPECT_FALSE(v3_mcu_time_sample_needs_retry(true, true));
  EXPECT_TRUE(v3_mcu_time_sample_needs_retry(false, true));
  EXPECT_TRUE(v3_mcu_time_sample_needs_retry(true, false));
}

TEST(V3McuTime, PreservesUint32MicrosecondWrapAndRejectsInvalidCounter)
{
  constexpr std::uint32_t reload = 167999U;
  std::uint32_t before_wrap = 0U;
  std::uint32_t after_wrap = 0U;

  ASSERT_TRUE(v3_mcu_time_from_systick(
    4294967U, reload, 83999U, false, &before_wrap));
  ASSERT_TRUE(v3_mcu_time_from_systick(
    4294968U, reload, reload, false, &after_wrap));

  EXPECT_EQ(before_wrap, 204U);
  EXPECT_EQ(after_wrap, 704U);
  EXPECT_EQ(after_wrap - before_wrap, 500U);
  EXPECT_FALSE(v3_mcu_time_from_systick(
    1U, reload, reload + 1U, false, &after_wrap));
  EXPECT_FALSE(v3_mcu_time_from_systick(
    1U, reload, reload, false, nullptr));
}
