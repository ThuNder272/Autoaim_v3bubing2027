#include "protocol/gimbal_v3.hpp"

#include <cmath>
#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

namespace {

TEST(GimbalV3Cpp, ReferenceRoundTripsSiUnitsAndDomainFlags)
{
  sf2::protocol::GimbalReference reference;
  reference.pose_epoch = 7;
  reference.control_enable = true;
  reference.target_valid = true;
  reference.fire_request = true;
  reference.velocity_valid = true;
  reference.acceleration_valid = true;
  reference.time_sync_valid = true;
  reference.reference_time_ec_us = 123456;
  reference.yaw_rad = 0.25;
  reference.pitch_down_rad = -0.10;
  reference.yaw_rate_rad_s = 1.25;
  reference.pitch_down_rate_rad_s = -2.50;
  reference.yaw_acceleration_rad_s2 = 3.75;
  reference.pitch_down_acceleration_rad_s2 = -4.50;

  const auto bytes = sf2::protocol::encode_reference(reference, 10, 120000);
  ASSERT_FALSE(bytes.empty());
  const auto decoded = sf2::protocol::decode_reference(bytes);
  ASSERT_TRUE(decoded.has_value());
  EXPECT_EQ(decoded->pose_epoch, 7u);
  EXPECT_TRUE(decoded->control_enable);
  EXPECT_TRUE(decoded->target_valid);
  EXPECT_TRUE(decoded->fire_request);
  EXPECT_TRUE(decoded->velocity_valid);
  EXPECT_TRUE(decoded->acceleration_valid);
  EXPECT_TRUE(decoded->time_sync_valid);
  EXPECT_EQ(decoded->reference_time_ec_us, 123456u);
  EXPECT_NEAR(decoded->yaw_rad, 0.25, 1e-6);
  EXPECT_NEAR(decoded->pitch_down_rad, -0.10, 1e-6);
  EXPECT_NEAR(decoded->yaw_rate_rad_s, 1.25, 1e-6);
  EXPECT_NEAR(decoded->pitch_down_rate_rad_s, -2.50, 1e-6);
  EXPECT_NEAR(decoded->yaw_acceleration_rad_s2, 3.75, 1e-6);
  EXPECT_NEAR(decoded->pitch_down_acceleration_rad_s2, -4.50, 1e-6);
}

TEST(GimbalV3Cpp, ReferenceNormalizesYawAndRoundsToNearestMicroradian)
{
  sf2::protocol::GimbalReference reference;
  reference.yaw_rad = 3.0 * std::acos(-1.0);
  reference.pitch_down_rad = 0.0000005;

  const auto bytes = sf2::protocol::encode_reference(reference, 1, 2);
  ASSERT_FALSE(bytes.empty());
  const auto decoded = sf2::protocol::decode_reference(bytes);
  ASSERT_TRUE(decoded.has_value());
  EXPECT_NEAR(decoded->yaw_rad, std::acos(-1.0), 1e-6);
  EXPECT_NEAR(decoded->pitch_down_rad, 0.000001, 1e-12);
}

TEST(GimbalV3Cpp, ReferenceRejectsNonFiniteAndOutOfRangeFixedPointValues)
{
  sf2::protocol::GimbalReference reference;
  reference.yaw_rad = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(sf2::protocol::encode_reference(reference, 1, 2).empty());

  reference.yaw_rad = 0.0;
  reference.pitch_down_rate_rad_s =
    static_cast<double>(std::numeric_limits<std::int32_t>::max()) / 1000000.0 + 1.0;
  EXPECT_TRUE(sf2::protocol::encode_reference(reference, 1, 2).empty());
}

TEST(GimbalV3Cpp, StateDecodesQ14AttitudeAndRejectsInvalidAttitude)
{
  sf2::protocol::GimbalState state;
  state.pose_epoch = 9;
  state.attitude_valid = true;
  state.yaw_rad = -0.75;
  state.pitch_down_rad = 0.20;
  state.yaw_rate_rad_s = 1.5;
  state.pitch_down_rate_rad_s = -2.0;
  state.attitude = Eigen::Quaterniond(0.5, 0.5, 0.5, 0.5);

  const auto bytes = sf2::protocol::encode_state(state, 3, 4);
  ASSERT_FALSE(bytes.empty());
  const auto decoded = sf2::protocol::decode_state(bytes);
  ASSERT_TRUE(decoded.has_value());
  EXPECT_TRUE(decoded->attitude_valid);
  EXPECT_NEAR(decoded->attitude.norm(), 1.0, 1e-12);
  EXPECT_NEAR(decoded->attitude.w(), 0.5, 1e-4);
  EXPECT_NEAR(decoded->yaw_rad, -0.75, 1e-6);
  EXPECT_NEAR(decoded->pitch_down_rad, 0.20, 1e-6);
  EXPECT_NEAR(decoded->yaw_rate_rad_s, 1.5, 1e-6);
  EXPECT_NEAR(decoded->pitch_down_rate_rad_s, -2.0, 1e-6);

  state.attitude_valid = false;
  const auto invalid_bytes = sf2::protocol::encode_state(state, 3, 4);
  ASSERT_FALSE(invalid_bytes.empty());
  EXPECT_FALSE(sf2::protocol::decode_state(invalid_bytes).has_value());
}

TEST(GimbalV3Cpp, StateRejectsQuaternionOutsideNormTolerance)
{
  sf2::protocol::GimbalState state;
  state.attitude_valid = true;
  state.attitude = Eigen::Quaterniond(1.2, 0.0, 0.0, 0.0);
  const auto bytes = sf2::protocol::encode_state(state, 3, 4);
  ASSERT_FALSE(bytes.empty());
  EXPECT_FALSE(sf2::protocol::decode_state(bytes).has_value());
}

TEST(GimbalV3Cpp, SyncMessagesRoundTripFourTimestampFields)
{
  const sf2::protocol::SyncRequest request{0x1234u, 100000u};
  const auto request_bytes = sf2::protocol::encode_sync_request(request, 5, 100000u);
  ASSERT_FALSE(request_bytes.empty());
  EXPECT_EQ(sf2::protocol::decode_sync_request(request_bytes), std::optional{request});

  const sf2::protocol::SyncResponse response{0x1234u, 100000u, 103500u, 103600u};
  const auto response_bytes = sf2::protocol::encode_sync_response(response, 6, 103600u);
  ASSERT_FALSE(response_bytes.empty());
  EXPECT_EQ(sf2::protocol::decode_sync_response(response_bytes), std::optional{response});
}

}  // namespace
