#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <type_traits>

#include <opencv2/core.hpp>

#include "tracking/absolute_aim_reference.hpp"
#include "tracking/auto_aim_bridge.hpp"

namespace
{

auto_aim::AimPoint world_point(double yaw, double pitch)
{
  auto_aim::AimPoint point;
  point.valid = true;
  point.yaw = yaw;
  point.pitch = pitch;
  return point;
}

}  // namespace

TEST(AbsoluteAimReference, CenteredTargetKeepsItsNonzeroWorldAngleAndPitchSign)
{
  const auto point = world_point(0.40, 0.15);

  const auto ref = sf2::tracking::make_angle_only_reference(point, 9, 123000, true);

  EXPECT_TRUE(ref.control_enable);
  EXPECT_TRUE(ref.target_valid);
  EXPECT_TRUE(ref.fire_request);
  EXPECT_TRUE(ref.time_sync_valid);
  EXPECT_EQ(ref.pose_epoch, 9u);
  EXPECT_EQ(ref.reference_time_ec_us, 123000u);
  EXPECT_NEAR(ref.yaw_rad, 0.40, 1e-9);
  EXPECT_NE(ref.yaw_rad, 0.0);
  EXPECT_NEAR(ref.pitch_down_rad, -point.pitch, 1e-9);
  EXPECT_FALSE(ref.velocity_valid);
  EXPECT_FALSE(ref.acceleration_valid);
  EXPECT_DOUBLE_EQ(ref.yaw_rate_rad_s, 0.0);
  EXPECT_DOUBLE_EQ(ref.pitch_down_rate_rad_s, 0.0);
  EXPECT_DOUBLE_EQ(ref.yaw_acceleration_rad_s2, 0.0);
  EXPECT_DOUBLE_EQ(ref.pitch_down_acceleration_rad_s2, 0.0);
}

TEST(AbsoluteAimReference, ChangingOnlyDetectionCenterCannotChangeWorldAngles)
{
  const auto point = world_point(-0.65, -0.08);
  const std::array<cv::Point, 2> displaced_detection_centers{
    cv::Point{110, 220}, cv::Point{530, 410}};

  std::array<sf2::protocol::GimbalReference, 2> references;
  for (std::size_t i = 0; i < displaced_detection_centers.size(); ++i) {
    SCOPED_TRACE(
      "detection center " + std::to_string(displaced_detection_centers[i].x) + "," +
      std::to_string(displaced_detection_centers[i].y));
    references[i] =
      sf2::tracking::make_angle_only_reference(point, 4, 88000, false);
  }

  EXPECT_DOUBLE_EQ(references[0].yaw_rad, references[1].yaw_rad);
  EXPECT_DOUBLE_EQ(references[0].pitch_down_rad, references[1].pitch_down_rad);
  EXPECT_DOUBLE_EQ(references[0].yaw_rad, point.yaw);
  EXPECT_DOUBLE_EQ(references[0].pitch_down_rad, -point.pitch);
}

TEST(AbsoluteAimReference, NormalizesYawIntoProtocolDomain)
{
  const auto point = world_point(3.0 * std::acos(-1.0), 0.0);

  const auto ref = sf2::tracking::make_angle_only_reference(point, 1, 2, false);

  EXPECT_NEAR(ref.yaw_rad, std::acos(-1.0), 1e-12);
}

TEST(AbsoluteAimReference, TrackResultSeparatesLegacyAndAbsoluteOutputs)
{
  static_assert(std::is_same_v<
                decltype(sf2::tracking::TrackResult::legacy_command),
                sf2::protocol::AimPacketCommand>);
  static_assert(std::is_same_v<
                decltype(sf2::tracking::TrackResult::absolute_reference),
                std::optional<sf2::protocol::GimbalReference>>);
}
