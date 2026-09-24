#include "protocol/gimbal_v3.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

#include "gimbal_v3_wire.h"
#include <gtest/gtest.h>

namespace {

TEST(GimbalV3Cpp, ReferenceEncoderMapsSiUnitsAndDomainFlagsIntoSharedCodec)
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
  gimbal_v3_reference_t wire{};
  ASSERT_TRUE(gimbal_v3_decode_reference(bytes.data(), bytes.size(), &wire));
  EXPECT_EQ(wire.pose_epoch, 7u);
  EXPECT_EQ(wire.flags, 0x003Fu);
  EXPECT_EQ(wire.reference_time_ec_us, 123456u);
  EXPECT_EQ(wire.yaw_ref_urad, 250000);
  EXPECT_EQ(wire.pitch_ref_urad, -100000);
  EXPECT_EQ(wire.yaw_vel_ref_urad_s, 1250000);
  EXPECT_EQ(wire.pitch_vel_ref_urad_s, -2500000);
  EXPECT_EQ(wire.yaw_acc_ref_urad_s2, 3750000);
  EXPECT_EQ(wire.pitch_acc_ref_urad_s2, -4500000);
}

TEST(GimbalV3Cpp, ReferenceDecoderMapsSharedCodecFieldsIntoSiUnits)
{
  const gimbal_v3_reference_t wire{
    7u, 0x003Fu, 123456u, 250000, -100000, 1250000, -2500000, 3750000, -4500000};
  std::array<std::uint8_t, GIMBAL_V3_REFERENCE_FRAME_SIZE> bytes{};
  ASSERT_EQ(
    gimbal_v3_encode_reference(bytes.data(), bytes.size(), 10u, 120000u, &wire), bytes.size());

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
  EXPECT_NEAR(decoded->yaw_rad, 0.25, 1e-12);
  EXPECT_NEAR(decoded->pitch_down_rad, -0.10, 1e-12);
  EXPECT_NEAR(decoded->yaw_rate_rad_s, 1.25, 1e-12);
  EXPECT_NEAR(decoded->pitch_down_rate_rad_s, -2.50, 1e-12);
  EXPECT_NEAR(decoded->yaw_acceleration_rad_s2, 3.75, 1e-12);
  EXPECT_NEAR(decoded->pitch_down_acceleration_rad_s2, -4.50, 1e-12);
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

TEST(GimbalV3Cpp, StateDecoderMapsAllFieldsAndNormalizesQ14WxyzAttitude)
{
  const gimbal_v3_state_t wire{
    9u, 2u, 0x0012u, 0x1234u, 77u, 0x55667788u,
    14000, 2000, -3000, 4000,
    -750000, 200000, 1500000, -2000000, 27500u, 42u};
  std::array<std::uint8_t, GIMBAL_V3_STATE_FRAME_SIZE> bytes{};
  ASSERT_EQ(gimbal_v3_encode_state(bytes.data(), bytes.size(), 3u, 4u, &wire), bytes.size());
  const auto decoded = sf2::protocol::decode_state(bytes);
  ASSERT_TRUE(decoded.has_value());
  EXPECT_EQ(decoded->pose_epoch, 9u);
  EXPECT_EQ(decoded->control_mode, 2u);
  EXPECT_EQ(decoded->status_flags, 0x0012u);
  EXPECT_TRUE(decoded->attitude_valid);
  EXPECT_EQ(decoded->last_command_sequence, 0x1234u);
  EXPECT_EQ(decoded->command_age_ms, 77u);
  EXPECT_EQ(decoded->echo_reference_time_ec_us, 0x55667788u);
  EXPECT_NEAR(decoded->attitude.norm(), 1.0, 1e-12);
  EXPECT_NEAR(decoded->raw_attitude_norm, 15000.0 / 16384.0, 1e-12);
  EXPECT_NEAR(decoded->attitude.w(), 14.0 / 15.0, 1e-12);
  EXPECT_NEAR(decoded->attitude.x(), 2.0 / 15.0, 1e-12);
  EXPECT_NEAR(decoded->attitude.y(), -3.0 / 15.0, 1e-12);
  EXPECT_NEAR(decoded->attitude.z(), 4.0 / 15.0, 1e-12);
  EXPECT_NEAR(decoded->yaw_rad, -0.75, 1e-12);
  EXPECT_NEAR(decoded->pitch_down_rad, 0.20, 1e-12);
  EXPECT_NEAR(decoded->yaw_rate_rad_s, 1.5, 1e-12);
  EXPECT_NEAR(decoded->pitch_down_rate_rad_s, -2.0, 1e-12);
  EXPECT_NEAR(decoded->bullet_speed_m_s, 27.5, 1e-12);
  EXPECT_EQ(decoded->bullet_count, 42u);
}

TEST(GimbalV3Cpp, StateDecoderRejectsMissingAttitudeValidFlag)
{
  const gimbal_v3_state_t wire{
    9u, 2u, 0u, 0u, 0u, 0u, 14000, 2000, -3000, 4000,
    0, 0, 0, 0, 0u, 0u};
  std::array<std::uint8_t, GIMBAL_V3_STATE_FRAME_SIZE> bytes{};
  ASSERT_EQ(gimbal_v3_encode_state(bytes.data(), bytes.size(), 3u, 4u, &wire), bytes.size());
  EXPECT_FALSE(sf2::protocol::decode_state(bytes).has_value());
}

TEST(GimbalV3Cpp, StateRejectsQuaternionOutsideNormTolerance)
{
  const gimbal_v3_state_t wire{
    0u, 0u, 0x0002u, 0u, 0u, 0u, 19661, 0, 0, 0,
    0, 0, 0, 0, 0u, 0u};
  std::array<std::uint8_t, GIMBAL_V3_STATE_FRAME_SIZE> bytes{};
  ASSERT_EQ(gimbal_v3_encode_state(bytes.data(), bytes.size(), 3u, 4u, &wire), bytes.size());
  EXPECT_FALSE(sf2::protocol::decode_state(bytes).has_value());
}

TEST(GimbalV3Cpp, ControlTelemetryDecoderMapsSharedCodecFieldsIntoSiUnits)
{
  const gimbal_v3_telemetry_t wire{
    -250000, 125000, 1500000, -2000000, 750000, -625000,
    750, -500, 0x4321u, -9000, 1000u, 1200u, 3u, 4u, 5u, 6u};
  std::array<std::uint8_t, GIMBAL_V3_TELEMETRY_FRAME_SIZE> bytes{};
  ASSERT_EQ(
    gimbal_v3_encode_telemetry(bytes.data(), bytes.size(), 3u, 4u, &wire), bytes.size());

  const auto decoded = sf2::protocol::decode_control_telemetry(bytes);
  ASSERT_TRUE(decoded.has_value());
  EXPECT_NEAR(decoded->yaw_position_error_rad, -0.25, 1e-12);
  EXPECT_NEAR(decoded->pitch_down_position_error_rad, 0.125, 1e-12);
  EXPECT_NEAR(decoded->yaw_rate_reference_rad_s, 1.5, 1e-12);
  EXPECT_NEAR(decoded->pitch_down_rate_reference_rad_s, -2.0, 1e-12);
  EXPECT_NEAR(decoded->yaw_rate_error_rad_s, 0.75, 1e-12);
  EXPECT_NEAR(decoded->pitch_down_rate_error_rad_s, -0.625, 1e-12);
  EXPECT_NEAR(decoded->yaw_output_fraction, 0.75, 1e-12);
  EXPECT_NEAR(decoded->pitch_down_output_fraction, -0.5, 1e-12);
  EXPECT_EQ(decoded->yaw_encoder, 0x4321u);
  EXPECT_NEAR(decoded->pitch_motor_rad, -std::acos(-1.0) / 20.0, 1e-12);
  EXPECT_EQ(decoded->control_loop_dt_us, 1000u);
  EXPECT_EQ(decoded->control_loop_dt_max_us, 1200u);
  EXPECT_EQ(decoded->rx_crc_error_count, 3u);
  EXPECT_EQ(decoded->rx_drop_count, 4u);
  EXPECT_EQ(decoded->yaw_saturation_count, 5u);
  EXPECT_EQ(decoded->pitch_saturation_count, 6u);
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
